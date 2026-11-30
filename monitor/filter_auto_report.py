# PlatformIO Device Monitor filter: automatically exports each Auto run
# (ik / pick and place / home / move) into a Notepad-friendly UTF-8 .txt report
# containing two parallel side-by-side tables:
#   - Table 1: Space Coordinates (Step, t, X, Y, Z, Pitch)
#   - Table 2: Error / Debug Parameters (Raw, ErrMax, AgeMax, Vmin, Load, Fail, St, Status)

from datetime import datetime
import os
import re

from platformio.device.monitor.filters.base import DeviceMonitorFilterBase


ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


def _strip_ansi(text):
    return ANSI_ESCAPE_RE.sub("", text)


def _pad_cell(value, width, align="left"):
    s = str(value)
    if len(s) > width:
        s = s[:width]
    if align == "right":
        return s.rjust(width)
    return s.ljust(width)


def _table_border(widths):
    return "+" + "+".join("-" * (w + 2) for w in widths) + "+"


def _table_row(cells, widths, aligns):
    parts = []
    for cell, width, align in zip(cells, widths, aligns):
        parts.append(" " + _pad_cell(cell, width, align) + " ")
    return "|" + "|".join(parts) + "|"


def _parse_telemetry_row(line):
    if not line.startswith("|") or not line.endswith("|"):
        return None
    parts = [p.strip() for p in line.strip("|").split("|")]
    if len(parts) < 13:
        return None
    if parts[0].lower() == "step":
        return None
    try:
        t_val = float(parts[1])
        x_val = float(parts[2])
        y_val = float(parts[3])
        z_val = float(parts[4])
        p_val = float(parts[5])
    except ValueError:
        return None

    return {
        "step": parts[0],
        "t": f"{t_val:.2f}",
        "x": f"{x_val:.1f}",
        "y": f"{y_val:.1f}",
        "z": f"{z_val:.1f}",
        "pitch": f"{p_val:.1f}",
        "raw": parts[6],
        "err": parts[7],
        "age": parts[8],
        "vmin": parts[9],
        "load": parts[10],
        "fail": parts[11],
        "st": parts[12],
    }


def _parse_fails(fail_str):
    try:
        vals = [int(v.strip()) for v in fail_str.split(",")]
        return vals if len(vals) == 5 else None
    except ValueError:
        return None


def _detect_run_kind(banners, rows):
    joined = " ".join(banners).upper()
    if "[PICK & PLACE" in joined or "[PICK " in joined:
        return "pick and place"
    if "[IK]" in joined or "[IK MOVE]" in joined:
        return "ik"
    if "[HOME]" in joined:
        return "home"
    if "[STAND]" in joined:
        return "stand"
    if "[MOVE]" in joined:
        return "move"
    if rows:
        first_step = rows[0]["step"].upper()
        if first_step.startswith("PP"):
            return "pick and place"
        if first_step == "HOME":
            return "home"
        if first_step == "STAND":
            return "stand"
        if first_step == "MOVE":
            return "move"
    return "ik"


def format_auto_report(session):
    rows = session["rows"]
    banners = session["banners"]
    events = session["events"]
    outcome = session["outcome"]
    kind = _detect_run_kind(banners, rows)

    t1_widths = [6, 6, 7, 7, 7, 6]
    t1_aligns = ["left", "right", "right", "right", "right", "right"]
    t1_headers = ["Buoc", "t(s)", "X(mm)", "Y(mm)", "Z(mm)", "Pitch"]

    t2_widths = [24, 10, 7, 6, 5, 19, 2, 18]
    t2_aligns = ["left", "right", "right", "right", "right", "left", "left", "left"]
    t2_headers = ["Raw [J1,J2,J3,J4,G]", "ErrMax", "AgeMax", "Vmin", "Load", "Fail[1,2,3,4,6]", "St", "Danh gia"]

    t1_border = _table_border(t1_widths)
    t2_border = _table_border(t2_widths)
    gap = "   "

    title_t1 = "[BANG 1: TOA DO KHONG GIAN (X, Y, Z, PITCH)]"
    title_t2 = "[BANG 2: THONG SO KIEM TRA LOI & DEBUG]"

    lines = []
    sep = "=" * (len(t1_border) + len(gap) + len(t2_border))
    lines.append(sep)
    lines.append(f"  KET QUA CHAY LENH : {kind.upper()}")
    lines.append(f"  Thoi gian ghi     : {session['started_at'].strftime('%Y-%m-%d %H:%M:%S')}")
    duration_str = rows[-1]["t"] + " s" if rows else "0.00 s"
    lines.append(f"  Trang thai cuoi   : {outcome} | Thoi luong: {duration_str} | So mau: {len(rows)}")
    if banners:
        for idx, b in enumerate(banners):
            label = "  Muc tieu / Lenh   : " if idx == 0 else "                    "
            lines.append(label + b)
    lines.append(sep)
    lines.append("")
    lines.append(f"  {title_t1.ljust(len(t1_border))}{gap}{title_t2}")
    lines.append(f"  {t1_border}{gap}{t2_border}")
    lines.append(f"  {_table_row(t1_headers, t1_widths, ['left'] * 6)}{gap}{_table_row(t2_headers, t2_widths, ['left'] * 8)}")
    lines.append(f"  {t1_border}{gap}{t2_border}")

    min_v = None
    max_age = 0
    max_err = 0.0
    max_err_label = "-"
    max_load = 0
    first_fails = None
    last_fails = None
    prev_fails = None
    fault_rows = 0

    for row in rows:
        cur_fails = _parse_fails(row["fail"])
        notes = []
        try:
            vmin = float(row["vmin"].rstrip("Vv"))
            if vmin > 0.0:
                min_v = vmin if min_v is None else min(min_v, vmin)
                if vmin < 6.8:
                    notes.append("AP_THAP")
        except ValueError:
            pass
        try:
            age_ms = int(row["age"].rstrip("ms"))
            max_age = max(max_age, age_ms)
            if age_ms > 300:
                notes.append("TRE_GOI")
        except ValueError:
            pass
        try:
            err_num = float(row["err"].split("(")[0].strip())
            if err_num >= max_err:
                max_err = err_num
                max_err_label = row["err"]
            if err_num > 50.0:
                notes.append("LECH_CAO")
        except ValueError:
            pass
        try:
            max_load = max(max_load, int(row["load"]))
        except ValueError:
            pass
        if row["st"] != "00":
            notes.append("ERR_SERVO")
        if cur_fails is not None:
            if first_fails is None:
                first_fails = cur_fails
            if prev_fails is not None and any(c > p for c, p in zip(cur_fails, prev_fails)):
                notes.append("ROT_GOI")
            last_fails = cur_fails
            prev_fails = cur_fails

        eval_text = "OK" if not notes else ",".join(notes)
        if eval_text != "OK":
            fault_rows += 1

        c1 = [row["step"], row["t"], row["x"], row["y"], row["z"], row["pitch"]]
        c2 = [row["raw"], row["err"], row["age"], row["vmin"], row["load"], row["fail"], row["st"], eval_text]
        lines.append(f"  {_table_row(c1, t1_widths, t1_aligns)}{gap}{_table_row(c2, t2_widths, t2_aligns)}")

    lines.append(f"  {t1_border}{gap}{t2_border}")
    lines.append("")
    lines.append("  [TOM TAT CHAN DOAN & DEBUG]")
    lines.append(f"  - Ket qua cuoi             : {outcome}")
    lines.append(f"  - Dien ap pin thap nhat    : {f'{min_v:.1f} V' if min_v is not None else 'N/A'} | Tuoi phan hoi cao nhat: {max_age} ms (nguong FAULT: 450 ms)")
    lines.append(f"  - Sai so bam lon nhat      : {max_err_label} | Tai PWM lon nhat: {max_load}")
    if first_fails is not None and last_fails is not None:
        deltas = [l - f for f, l in zip(first_fails, last_fails)]
        lines.append(
            f"  - Loi mat goi [1,2,3,4,6]  : Cuoi = {last_fails} | Phat sinh trong lan chay = {deltas}"
        )
    lines.append(f"  - So mau co canh bao       : {fault_rows}/{len(rows)}")
    if events:
        lines.append("")
        lines.append("  [NHAT KY SU KIEN & CHI TIET LOI]")
        for ev in events:
            lines.append(f"    * {ev}")
    lines.append(sep)
    return kind, "\r\n".join(lines) + "\r\n"


class AutoReportFilter(DeviceMonitorFilterBase):
    NAME = "auto_report"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._line_buf = ""
        self._recent_banners = []
        self._session = None

    def __call__(self):
        return self

    def __del__(self):
        if self._session is not None:
            self._finalize_session("INTERRUPTED (Monitor closed)")

    def _start_session(self):
        self._session = {
            "started_at": datetime.now(),
            "banners": list(self._recent_banners),
            "rows": [],
            "events": [],
            "outcome": "RUNNING",
        }
        self._recent_banners = []

    def _finalize_session(self, outcome):
        if self._session is None:
            return None
        self._session["outcome"] = outcome
        kind, content = format_auto_report(self._session)
        stamp = self._session["started_at"].strftime("%Y-%m-%d %H-%M-%S")
        base_dir = self.project_dir or os.getcwd()
        result_dir = os.path.join(base_dir, "RESULT")
        os.makedirs(result_dir, exist_ok=True)
        filename = f"Kết quả chạy lệnh {kind} ({stamp}).txt"
        out_path = os.path.join(result_dir, filename)
        suffix_idx = 2
        while os.path.exists(out_path):
            out_path = os.path.join(result_dir, f"Kết quả chạy lệnh {kind} ({stamp})_{suffix_idx}.txt")
            suffix_idx += 1
        with open(out_path, "w", encoding="utf-8-sig", newline="") as fp:
            fp.write(content)
        self._session = None
        return out_path

    def _process_line(self, raw_line):
        line = _strip_ansi(raw_line).strip()
        if not line:
            return None

        if line.startswith(">>> [") and any(
            tag in line for tag in ("[IK]", "[HOME]", "[STAND]", "[MOVE]", "[PICK & PLACE STARTED]", "[PICK ")
        ):
            if self._session is None:
                if "[PICK & PLACE STARTED]" in line and self._recent_banners and "[PICK " in self._recent_banners[-1]:
                    self._recent_banners.append(line)
                else:
                    self._recent_banners = [line]
            else:
                self._session["events"].append(line)
            return None

        if line.startswith("| Step") and "X(mm)" in line:
            if self._session is None:
                self._start_session()
            return None

        if self._session is None:
            return None

        row = _parse_telemetry_row(line)
        if row is not None:
            self._session["rows"].append(row)
            return None

        if line.startswith("ARM STOP:") or line.startswith("ARM FAULT:"):
            self._session["events"].append(line)
            return self._finalize_session(line)

        if not line.startswith("+---"):
            self._session["events"].append(line)
        return None

    def rx(self, text):
        saved_paths = []
        self._line_buf += text
        while "\n" in self._line_buf:
            raw_line, self._line_buf = self._line_buf.split("\n", 1)
            saved = self._process_line(raw_line)
            if saved:
                saved_paths.append(saved)
        if saved_paths:
            suffix = "".join(f"\r\n--- [AUTO REPORT] Da luu file: {p}\r\n" for p in saved_paths)
            return text + suffix
        return text
