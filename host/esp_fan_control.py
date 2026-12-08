#!/usr/bin/env python3
"""Управление парой вентиляторов на ESP32-C3 по температуре дисков.

Цикл раз в interval секунд:
  1. читает температуру всех дисков через smartctl (спящие HDD не будит);
  2. берёт максимальную температуру;
  3. пропускает её через гистерезис и переводит в скорость по кривой;
  4. отправляет скорость на ESP32 (POST /speed) - это же служит сигналом «ПК жив»;
  5. из ответа берёт обороты, режим, аварию и температуру чипа ESP и пишет в лог;
  6. если ESP в аварии, а оба вентилятора снова крутятся reset_after секунд подряд,
     сбрасывает аварию (POST /alarm/reset). Если авария повторилась в течение
     repeat_window после автосброса - больше не сбрасывает, нужен ручной сброс.

Только стандартная библиотека Python 3.7+, нужен smartmontools 7.0+ (ключ -j).
"""
from __future__ import annotations

import argparse
import configparser
import http.client
import json
import logging
import logging.handlers
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

log = logging.getLogger("esp-fan")

DEFAULT_CONFIG_PATHS = (
    "/etc/esp-fan.conf",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "esp-fan.conf"),
)

DEFAULTS = {
    "esp": {
        "host": "esp-fan.lan",
        "port": "80",
        "timeout": "5",
    },
    "disks": {
        "devices": "auto",
        "exclude": "",
        "skip_standby": "yes",
        "smartctl": "smartctl",
    },
    "control": {
        "interval": "30",
        "curve": "30:25, 35:35, 38:50, 40:65, 43:80, 45:100",
        "hysteresis": "2",
        "sleep_duty": "25",
        "fallback_duty": "70",
    },
    "log": {
        "level": "INFO",
        "file": "",
        "status_interval": "300",
    },
    "alarm": {
        "auto_reset": "yes",
        "reset_after": "600",
        "min_rpm": "300",
        "repeat_window": "3600",
        "state_file": "/var/lib/esp-fan/state.json",
    },
}

# Ошибки сети и разбора ответа ESP
ESP_ERRORS = (OSError, ValueError, http.client.HTTPException)


class ConfigError(Exception):
    pass


class SmartctlMissing(Exception):
    pass


# ---------------------------------------------------------------- конфиг

def _split_list(text: str) -> list[str]:
    return [item.strip() for item in text.replace("\n", ",").split(",") if item.strip()]


def _percent(value: str, name: str) -> int:
    try:
        v = int(value)
    except ValueError:
        raise ConfigError(f"{name}: ожидается целое число 0..100, получено {value!r}")
    if not 0 <= v <= 100:
        raise ConfigError(f"{name}: ожидается 0..100, получено {v}")
    return v


def parse_curve(text: str) -> list[tuple[float, int]]:
    """'30:25, 35:35' -> [(30.0, 25), (35.0, 35)], отсортировано по температуре."""
    points = []
    for item in _split_list(text):
        try:
            temp_s, duty_s = item.split(":")
            temp = float(temp_s)
        except ValueError:
            raise ConfigError(f"curve: точка {item!r} должна быть в виде ТЕМПЕРАТУРА:СКОРОСТЬ")
        points.append((temp, _percent(duty_s.strip(), f"curve, точка {item!r}")))
    if not points:
        raise ConfigError("curve: нужна хотя бы одна точка")
    points.sort()
    temps = [t for t, _ in points]
    if len(set(temps)) != len(temps):
        raise ConfigError("curve: температуры в точках не должны повторяться")
    return points


class Config:
    def __init__(self, cp: configparser.ConfigParser):
        try:
            self.host = cp.get("esp", "host")
            self.port = cp.getint("esp", "port")
            self.timeout = cp.getfloat("esp", "timeout")

            devices = cp.get("disks", "devices").strip()
            self.devices = None if devices.lower() == "auto" else _split_list(devices)
            self.exclude = set(_split_list(cp.get("disks", "exclude")))
            self.skip_standby = cp.getboolean("disks", "skip_standby")
            self.smartctl = cp.get("disks", "smartctl")

            self.interval = cp.getfloat("control", "interval")
            self.curve = parse_curve(cp.get("control", "curve"))
            self.hysteresis = cp.getfloat("control", "hysteresis")
            self.sleep_duty = _percent(cp.get("control", "sleep_duty"), "sleep_duty")
            self.fallback_duty = _percent(cp.get("control", "fallback_duty"), "fallback_duty")

            self.log_level = cp.get("log", "level").upper()
            self.log_file = cp.get("log", "file").strip()
            self.status_interval = cp.getfloat("log", "status_interval")

            self.auto_reset = cp.getboolean("alarm", "auto_reset")
            self.reset_after = cp.getfloat("alarm", "reset_after")
            self.alarm_min_rpm = cp.getint("alarm", "min_rpm")
            self.repeat_window = cp.getfloat("alarm", "repeat_window")
            self.state_file = cp.get("alarm", "state_file").strip()
        except (ValueError, configparser.Error) as e:
            raise ConfigError(str(e))

        if self.reset_after < 0 or self.repeat_window < 0 or self.alarm_min_rpm < 0:
            raise ConfigError("reset_after, repeat_window и min_rpm не могут быть отрицательными")

        if self.interval < 5:
            raise ConfigError("interval: не меньше 5 секунд")
        if self.hysteresis < 0:
            raise ConfigError("hysteresis: не может быть отрицательным")
        if self.log_level not in ("DEBUG", "INFO", "WARNING", "ERROR"):
            raise ConfigError("level: DEBUG, INFO, WARNING или ERROR")


def load_config(path: str | None) -> tuple[Config, str | None]:
    cp = configparser.ConfigParser(inline_comment_prefixes=("#", ";"))
    cp.read_dict(DEFAULTS)
    if path:
        if not cp.read(path, encoding="utf-8"):
            raise ConfigError(f"не удалось прочитать конфиг {path}")
        used = path
    else:
        used = next((p for p in DEFAULT_CONFIG_PATHS if os.path.isfile(p)), None)
        if used:
            cp.read(used, encoding="utf-8")
    return Config(cp), used


# ---------------------------------------------------------------- кривая и гистерезис

def curve_duty(curve: list[tuple[float, int]], temp: float) -> int:
    """Скорость по кривой с линейной интерполяцией между точками."""
    if temp <= curve[0][0]:
        return curve[0][1]
    if temp >= curve[-1][0]:
        return curve[-1][1]
    for (t0, d0), (t1, d1) in zip(curve, curve[1:]):
        if t0 <= temp <= t1:
            return int(round(d0 + (d1 - d0) * (temp - t0) / (t1 - t0)))
    return curve[-1][1]  # недостижимо


class Hysteresis:
    """Рост температуры учитывается сразу, снижение - только когда она упала
    на delta градусов ниже той, по которой выставлена текущая скорость."""

    def __init__(self, delta: float):
        self.delta = delta
        self.ref: float | None = None

    def update(self, temp: float) -> float:
        if self.ref is None or temp > self.ref or temp <= self.ref - self.delta:
            self.ref = temp
        return self.ref

    def reset(self) -> None:
        self.ref = None


# ---------------------------------------------------------------- диски

def run_smartctl(smartctl: str, args: list[str]) -> dict | None:
    cmd = [smartctl, "-j", *args]  # ключи до имени устройства
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    except FileNotFoundError:
        raise SmartctlMissing(f"не найден {smartctl}: установите smartmontools")
    except subprocess.TimeoutExpired:
        log.warning("smartctl завис: %s", " ".join(cmd))
        return None
    # Ненулевой код у smartctl - битовая маска (в т.ч. предупреждения о здоровье диска),
    # поэтому смотрим на сам JSON, а не на код возврата.
    try:
        return json.loads(proc.stdout)
    except ValueError:
        log.debug("smartctl вернул не JSON (%s): %s", " ".join(cmd), proc.stderr.strip() or proc.stdout.strip())
        return None


def scan_devices(cfg: Config) -> list[tuple[str, str | None]]:
    if cfg.devices is not None:
        return [(name, None) for name in cfg.devices if name not in cfg.exclude]
    data = run_smartctl(cfg.smartctl, ["--scan"])
    if not data:
        return []
    found = []
    for dev in data.get("devices", []):
        name = dev.get("name")
        if name and name not in cfg.exclude:
            found.append((name, dev.get("type")))
    return found


def extract_temperature(data: dict) -> float | None:
    temp = data.get("temperature")
    if isinstance(temp, dict) and isinstance(temp.get("current"), (int, float)):
        return float(temp["current"])
    nvme = data.get("nvme_smart_health_information_log")
    if isinstance(nvme, dict) and isinstance(nvme.get("temperature"), (int, float)):
        return float(nvme["temperature"])
    # Запасной путь для старых ATA: атрибуты 194 / 190, текущее значение в младшем байте raw
    table = (data.get("ata_smart_attributes") or {}).get("table") or []
    for attr_id in (194, 190):
        for attr in table:
            raw = (attr.get("raw") or {}).get("value")
            if attr.get("id") == attr_id and isinstance(raw, int) and 0 < (raw & 0xFF) < 100:
                return float(raw & 0xFF)
    return None


def is_standby(data: dict) -> bool:
    messages = (data.get("smartctl") or {}).get("messages") or []
    text = " ".join(str(m.get("string", "")) for m in messages).upper()
    return "STANDBY" in text or "SLEEP" in text


def read_disk(cfg: Config, name: str, dev_type: str | None) -> tuple[str, float | None]:
    """Возвращает ('ok', t), ('standby', None) или ('error', None)."""
    args = ["-A"]
    if cfg.skip_standby:
        args += ["-n", "standby"]  # не раскручивать спящий HDD ради замера
    if dev_type:
        args += ["-d", dev_type]
    args.append(name)
    data = run_smartctl(cfg.smartctl, args)
    if data is None:
        return "error", None
    temp = extract_temperature(data)
    if temp is not None and 0 < temp < 120:
        return "ok", temp
    if is_standby(data):
        return "standby", None
    return "error", None


# ---------------------------------------------------------------- ESP32

class EspClient:
    def __init__(self, host: str, port: int, timeout: float):
        self.base = f"http://{host}:{port}"
        self.timeout = timeout

    def _request(self, method: str, path: str, fields: dict | None = None) -> dict:
        body = urllib.parse.urlencode(fields).encode() if fields is not None else None
        req = urllib.request.Request(self.base + path, data=body, method=method)
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def set_speed(self, duty: int) -> dict:
        return self._request("POST", "/speed", {"duty": duty})

    def status(self) -> dict:
        return self._request("GET", "/status")

    def reset_alarm(self) -> dict:
        return self._request("POST", "/alarm/reset", {})


# ---------------------------------------------------------------- управление

def short(name: str) -> str:
    return os.path.basename(name)


def human_duration(sec: float) -> str:
    if sec < 60:
        return f"{sec:.0f} с"
    if sec < 3600 or sec % 3600:
        return f"{sec / 60:.0f} мин"
    return f"{sec / 3600:.0f} ч"


class Controller:
    def __init__(self, cfg: Config, dry_run: bool = False):
        self.cfg = cfg
        self.dry_run = dry_run
        self.esp = EspClient(cfg.host, cfg.port, cfg.timeout)
        self.hyst = Hysteresis(cfg.hysteresis)
        self.esp_ok: bool | None = None       # None - ещё не обращались
        self.sent_duty: int | None = None
        self.alarm = False
        self.esp_uptime: int | None = None
        self.failed_disks: set[str] = set()
        self.no_data = False
        self.last_status_log = 0.0
        self.last_alarm_log = 0.0
        # Автосброс аварии
        self.alarm_ok_since: float | None = None   # monotonic: с какого момента при аварии оба вентилятора крутятся
        self.last_auto_reset: float | None = None  # time.time() последнего автосброса, хранится в state_file
        self.auto_blocked = False                  # авария повторилась после автосброса - только ручной сброс
        self.state_warned = False
        self.load_state()

    # --- история автосбросов между перезапусками скрипта
    def load_state(self) -> None:
        path = self.cfg.state_file
        if not path or not os.path.isfile(path):
            return
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            last = data.get("last_auto_reset")
            self.last_auto_reset = float(last) if last is not None else None
            self.auto_blocked = bool(data.get("auto_blocked"))
        except (OSError, ValueError, TypeError, AttributeError) as e:
            log.warning("Не удалось прочитать %s: %s", path, e)

    def save_state(self) -> None:
        path = self.cfg.state_file
        if not path or self.dry_run:
            return
        data = {"last_auto_reset": self.last_auto_reset, "auto_blocked": self.auto_blocked}
        try:
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(data, f)
            os.replace(tmp, path)
        except OSError as e:
            if not self.state_warned:
                log.warning("Не удалось сохранить %s: %s. История автосбросов не переживёт перезапуск скрипта.",
                            path, e)
                self.state_warned = True

    # --- температура -> скорость
    def compute(self) -> tuple[int, dict[str, float], str]:
        devices = scan_devices(self.cfg)
        temps: dict[str, float] = {}
        sleeping: list[str] = []
        failed: set[str] = set()
        for name, dev_type in devices:
            state, temp = read_disk(self.cfg, name, dev_type)
            if state == "ok":
                temps[name] = temp
            elif state == "standby":
                sleeping.append(name)
            else:
                failed.add(name)

        for name in sorted(failed - self.failed_disks):
            log.warning("Не удалось прочитать температуру %s", name)
        for name in sorted(self.failed_disks - failed):
            log.info("Температура %s снова читается", name)
        self.failed_disks = failed

        if temps:
            if self.no_data:
                log.info("Температура дисков снова доступна")
                self.no_data = False
            hottest = max(temps, key=temps.get)
            ref = self.hyst.update(temps[hottest])
            duty = curve_duty(self.cfg.curve, ref)
            reason = f"макс. {temps[hottest]:.0f}°C ({short(hottest)}), по кривой от {ref:.0f}°C"
            return duty, temps, reason

        self.hyst.reset()
        if devices and len(sleeping) == len(devices):
            return self.cfg.sleep_duty, temps, "все диски спят"
        if not self.no_data:
            log.error("Нет ни одной температуры дисков (найдено дисков: %d), ставлю fallback_duty %d%%",
                      len(devices), self.cfg.fallback_duty)
            self.no_data = True
        return self.cfg.fallback_duty, temps, "нет данных о температуре"

    # --- один цикл
    def cycle(self, force_status: bool = False) -> None:
        duty, temps, reason = self.compute()
        temps_text = ", ".join(f"{short(n)} {t:.0f}°C" for n, t in sorted(temps.items())) or "нет"

        if self.dry_run:
            log.info("[dry-run] диски: %s -> скорость %d%% (%s)", temps_text, duty, reason)
            return

        try:
            st = self.esp.set_speed(duty)
        except ESP_ERRORS as e:
            if self.esp_ok is not False:
                log.error("ESP32 недоступна (%s): %s. Она держит последнюю скорость, "
                          "а через 5 минут без команд перейдёт на безопасную.", self.esp.base, e)
            self.esp_ok = False
            self.alarm_ok_since = None  # «подряд» без наблюдения не считается
            return

        if self.esp_ok is False:
            log.info("Связь с ESP32 восстановлена, скорость отправлена повторно")
        elif self.esp_ok is None:
            log.info("ESP32 на связи: %s, IP %s", self.esp.base, st.get("ip"))
        self.esp_ok = True

        self.check_esp(st)
        self.handle_alarm(st)

        if duty != self.sent_duty:
            prev = "-" if self.sent_duty is None else f"{self.sent_duty}%"
            log.info("Скорость %s -> %d%% (%s)", prev, duty, reason)
            self.sent_duty = duty

        now = time.monotonic()
        if force_status or now - self.last_status_log >= self.cfg.status_interval:
            self.last_status_log = now
            log.info("Диски: %s | скорость %s%% (%s) | об/мин %s | чип ESP %s°C | WiFi %s дБм",
                     temps_text, st.get("duty"), st.get("mode"),
                     "/".join(str(r) for r in st.get("rpm", [])),
                     st.get("chip_temp_c"), st.get("rssi"))

    def check_esp(self, st: dict) -> None:
        rebooted = False
        uptime = st.get("uptime_s")
        if isinstance(uptime, int):
            if self.esp_uptime is not None and uptime < self.esp_uptime:
                log.warning("ESP32 перезагрузилась (uptime %d с)", uptime)
                rebooted = True
            self.esp_uptime = uptime

        alarm = bool(st.get("alarm"))
        now = time.monotonic()
        state_changed = False

        if alarm and not self.alarm:
            self.alarm_ok_since = None
            if (self.cfg.auto_reset and not self.auto_blocked and self.last_auto_reset is not None
                    and time.time() - self.last_auto_reset < self.cfg.repeat_window):
                self.auto_blocked = True
                state_changed = True
                log.error("Авария повторилась через %s после автосброса: вентилятор, похоже, неисправен. "
                          "Автосброс отключён, авария останется до ручного сброса.",
                          human_duration(time.time() - self.last_auto_reset))

        if alarm and (not self.alarm or now - self.last_alarm_log >= self.cfg.status_interval):
            self.last_alarm_log = now
            fans = ", ".join(str(f) for f in st.get("alarm_fans", [])) or "?"
            log.error("АВАРИЯ: остановился вентилятор %s (об/мин %s), ESP держит %s%%. %s "
                      "Ручной сброс после проверки: curl -X POST %s/alarm/reset",
                      fans, self.rpm_text(st), st.get("duty"), self.auto_reset_hint(), self.esp.base)
        elif not alarm and self.alarm:
            if rebooted:
                log.info("Авария снята перезагрузкой ESP32")
            else:
                log.info("Авария сброшена вручную")
                if self.last_auto_reset is not None:
                    self.last_auto_reset = None  # человек проверил вентилятор - история автосбросов обнуляется
                    state_changed = True

        if not alarm and self.auto_blocked:
            self.auto_blocked = False  # блокировка нужна, только пока авария активна
            state_changed = True

        self.alarm = alarm
        if state_changed:
            self.save_state()

    @staticmethod
    def rpm_text(st: dict) -> str:
        return "/".join(str(r) for r in st.get("rpm", []))

    def auto_reset_hint(self) -> str:
        if not self.cfg.auto_reset:
            return "Автосброс выключен."
        if self.auto_blocked:
            return "Автосброс отключён: авария повторилась после автосброса."
        return f"Автосброс после {human_duration(self.cfg.reset_after)} нормальной работы обоих вентиляторов."

    # --- автосброс аварии
    def handle_alarm(self, st: dict) -> None:
        if not self.alarm or not self.cfg.auto_reset or self.auto_blocked:
            self.alarm_ok_since = None
            return
        rpm = st.get("rpm") or []
        spinning = bool(rpm) and all(isinstance(r, (int, float)) and r >= self.cfg.alarm_min_rpm for r in rpm)
        now = time.monotonic()
        if not spinning:
            if self.alarm_ok_since is not None:
                log.warning("Обороты снова ниже %d (об/мин %s), отсчёт до автосброса начат заново",
                            self.cfg.alarm_min_rpm, self.rpm_text(st))
            self.alarm_ok_since = None
            return
        if self.alarm_ok_since is None:
            self.alarm_ok_since = now
            log.info("Оба вентилятора крутятся (об/мин %s). Если так продержится %s, авария сбросится автоматически",
                     self.rpm_text(st), human_duration(self.cfg.reset_after))
            return
        if now - self.alarm_ok_since >= self.cfg.reset_after:
            self.auto_reset(st)

    def auto_reset(self, st: dict) -> None:
        try:
            after = self.esp.reset_alarm()
        except ESP_ERRORS as e:
            log.error("Не удалось сбросить аварию на ESP32: %s. Повторю в следующем цикле.", e)
            return
        if after.get("alarm"):
            log.error("ESP32 не сняла аварию по запросу сброса")
            return
        self.alarm = False
        self.alarm_ok_since = None
        self.last_auto_reset = time.time()
        self.save_state()
        log.warning("Авария сброшена автоматически: оба вентилятора крутились %s подряд (об/мин %s). "
                    "Если она повторится в течение %s, автосброса уже не будет.",
                    human_duration(self.cfg.reset_after), self.rpm_text(st), human_duration(self.cfg.repeat_window))


# ---------------------------------------------------------------- запуск

def setup_logging(cfg: Config) -> None:
    root = logging.getLogger()
    root.setLevel(cfg.log_level)
    console = logging.StreamHandler(sys.stdout)
    # Под systemd время ставит journald
    fmt = "%(levelname)s %(message)s" if os.environ.get("JOURNAL_STREAM") else "%(asctime)s %(levelname)s %(message)s"
    console.setFormatter(logging.Formatter(fmt, "%Y-%m-%d %H:%M:%S"))
    root.addHandler(console)
    if cfg.log_file:
        fh = logging.handlers.RotatingFileHandler(cfg.log_file, maxBytes=1_000_000, backupCount=3, encoding="utf-8")
        fh.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(message)s", "%Y-%m-%d %H:%M:%S"))
        root.addHandler(fh)


def main() -> int:
    parser = argparse.ArgumentParser(description="Управление вентиляторами ESP32-C3 по температуре дисков")
    parser.add_argument("-c", "--config", help="путь к конфигу (по умолчанию /etc/esp-fan.conf или esp-fan.conf рядом со скриптом)")
    parser.add_argument("--once", action="store_true", help="один цикл с подробным выводом и выход")
    parser.add_argument("--dry-run", action="store_true", help="только посчитать скорость, ничего не отправлять на ESP")
    args = parser.parse_args()

    try:
        cfg, cfg_path = load_config(args.config)
    except ConfigError as e:
        print(f"Ошибка конфига: {e}", file=sys.stderr)
        return 2

    setup_logging(cfg)
    log.info("Старт: конфиг %s, ESP %s:%d, опрос раз в %.0f с, гистерезис %.1f°C",
             cfg_path or "встроенный по умолчанию", cfg.host, cfg.port, cfg.interval, cfg.hysteresis)
    if cfg.auto_reset:
        log.info("Автосброс аварии: после %s работы обоих вентиляторов от %d об/мин, "
                 "повтор в течение %s после автосброса - только ручной сброс",
                 human_duration(cfg.reset_after), cfg.alarm_min_rpm, human_duration(cfg.repeat_window))
    else:
        log.info("Автосброс аварии выключен, только ручной сброс")
    if cfg.interval >= 300:
        log.warning("interval %.0f с: ESP32 без команд дольше 5 минут уходит на безопасную скорость", cfg.interval)

    ctl = Controller(cfg, dry_run=args.dry_run)

    if args.once:
        try:
            ctl.cycle(force_status=True)
        except SmartctlMissing as e:
            log.critical("%s", e)
            return 1
        return 0 if (args.dry_run or ctl.esp_ok) else 1

    stop = threading.Event()

    def on_signal(signum, _frame):
        log.info("Получен сигнал %s, выхожу", signal.Signals(signum).name)
        stop.set()

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    while not stop.is_set():
        started = time.monotonic()
        try:
            ctl.cycle()
        except SmartctlMissing as e:
            log.critical("%s", e)
            return 1
        except Exception:
            log.exception("Непредвиденная ошибка в цикле, продолжаю")
        stop.wait(max(0.0, cfg.interval - (time.monotonic() - started)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
