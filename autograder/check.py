"""Completeness and metric checks for one submission folder. Student files are only parsed, never executed.

    python autograder/check.py lab14 submissions/lab14/<github-login>
"""
import hashlib
import io
import json
import re
import sys
import zipfile
from pathlib import Path

import numpy as np

from slam import run_ekf_slam

HERE = Path(__file__).resolve().parent
LABS = json.loads((HERE / "labs.json").read_text(encoding="utf-8"))
MAX_BYTES = 20_000_000
SAFE_NAME = re.compile(r"^(logs/)?[A-Za-z0-9_][A-Za-z0-9_.\-]*$")


class Report:
    def __init__(self):
        self.completeness, self.metrics, self.table, self.notes, self.hashes = [], [], [], [], {}

    @staticmethod
    def score(checks):
        return sum(ok for ok, _ in checks) / len(checks) if checks else 0.0

    def markdown(self, lab):
        out = [f"## {lab}: {LABS[lab]['title']}", ""]
        for title, checks in (("Комплектность", self.completeness), ("Метрики", self.metrics)):
            out += [f"### {title}"] + [f"- {'✅' if ok else '❌'} {text}" for ok, text in checks] + [""]
        if self.table:
            keys = list(self.table[0])
            out += ["| " + " | ".join(keys) + " |", "|" + "---|" * len(keys)]
            out += ["| " + " | ".join(str(row.get(k, "")) for k in keys) + " |" for row in self.table] + [""]
        out += [f"> {note}" for note in self.notes]
        return "\n".join(out)

    @property
    def passed(self):
        return all(ok for ok, _ in self.completeness + self.metrics)


def read(folder, name):
    """Read a file of the submission, refusing anything that leaves the folder or is too large."""
    if not isinstance(name, str) or not SAFE_NAME.match(name):
        raise ValueError("недопустимое имя файла")
    path = folder / name
    if path.is_symlink() or not path.resolve().is_relative_to(folder.resolve()):
        raise ValueError(f"{name}: ссылки запрещены")
    if path.stat().st_size > MAX_BYTES:
        raise ValueError(f"{name}: файл больше {MAX_BYTES // 10**6} МБ")
    return path.read_bytes()


def csv_rows(data, columns):
    rows = []
    for number, line in enumerate(data.decode("utf-8-sig").splitlines(), 1):
        if not line.strip():
            continue
        try:
            row = [float(x) for x in line.split(",")]
        except ValueError:
            if not rows:
                continue  # header
            raise ValueError(f"строка {number}: не числа") from None
        if len(row) != columns or not np.isfinite(row).all():
            raise ValueError(f"строка {number}: ожидалось {columns} чисел")
        rows.append(row)
    if len(rows) < 2:
        raise ValueError("меньше двух строк данных")
    return np.array(rows)


def odometry(enc_l, enc_r, gyro, t, r, width):
    """Angles in rad, gyro in mdeg/s, t in ms. Returns per-step distance, dt and both headings."""
    dt = np.diff(t, prepend=t[0]) / 1000
    if (dt < 0).any():
        raise ValueError("время в логе убывает")
    ds = np.diff((enc_l + enc_r) / 2 * r, prepend=(enc_l[0] + enc_r[0]) / 2 * r)
    th_gyro = np.cumsum(np.radians(gyro / 1000) * dt)
    th_enc = (enc_r - enc_l - (enc_r[0] - enc_l[0])) * r / width
    return ds, dt, th_gyro, th_enc


def integrate(ds, th):
    return np.c_[np.cumsum(ds * np.cos(th)), np.cumsum(ds * np.sin(th))]


def distance_to_polyline(points, path):
    a, b = path[:-1], path[1:]
    ab = b - a
    length = np.maximum((ab ** 2).sum(1), 1e-12)
    best = np.full(len(points), np.inf)
    for start, vec, ln in zip(a, ab, length):
        u = np.clip((points - start) @ vec / ln, 0, 1)
        best = np.minimum(best, np.hypot(*(points - start - u[:, None] * vec).T))
    return best


def corner_cut(traj, path):
    cuts = []
    for p0, p1, p2 in zip(path[:-2], path[1:-1], path[2:]):
        u, v = p1 - p0, p2 - p1
        turn = abs(np.arctan2(u[0] * v[1] - u[1] * v[0], u @ v))
        if turn > np.radians(30):
            cuts.append(np.hypot(*(traj - p1).T).min())
    return max(cuts, default=0.0)


def check_lab14(folder, meta, report):
    path = csv_rows(read(folder, "path.csv"), 2)
    r, width = float(meta["r"]), float(meta["B"])
    scale = np.pi / 180 if meta.get("encoder_unit", "rad") == "deg" else 1.0
    runs = []
    for run in meta.get("runs", [])[:30]:
        name = run.get("file")
        try:
            data = read(folder, name)
            left, right, gyro, t = csv_rows(data, 4).T
            ds, _, th, _ = odometry(left * scale, right * scale, gyro, t, r, width)
            traj = integrate(ds, th)
            method, real = str(run["method"]), bool(run.get("real"))
            if method not in ("pure_pursuit", "go_to_goal", "move_to_pose"):
                raise ValueError("неизвестный method")
            ld = float(run["Ld"]) if method == "pure_pursuit" else None
        except (OSError, ValueError, KeyError, TypeError) as exc:
            report.metrics.append((False, f"прогон не разобран: {type(exc).__name__}"
                                   + (f": {exc}" if isinstance(exc, ValueError) else "")))
            continue
        report.hashes[name] = hashlib.sha256(data).hexdigest()
        end = float(np.hypot(*(traj[-1] - path[-1])))
        runs.append((method, ld, real, end))
        report.table.append({"прогон": name, "метод": method, "L_d, м": ld if ld is not None else "—",
                             "робот": "реальный" if real else "симулятор",
                             "RMS, см": round(100 * float(np.sqrt((distance_to_polyline(traj, path) ** 2).mean())), 1),
                             "срез угла, см": round(100 * float(corner_cut(traj, path)), 1),
                             "время, с": round(float(t[-1] - t[0]) / 1000, 1),
                             "до конца пути, см": round(100 * end, 1)})
    sweep = {ld for method, ld, real, _ in runs if method == "pure_pursuit" and not real}
    report.metrics.append((len(sweep) >= 4, f"развёртка L_d в симуляторе: {len(sweep)} значений (нужно ≥ 4)"))
    for method in ("go_to_goal", "move_to_pose"):
        report.metrics.append((any(m == method for m, *_ in runs), f"есть прогон для сравнения: {method}"))
    real = [end for method, _, is_real, end in runs if method == "pure_pursuit" and is_real]
    report.metrics.append((bool(real), "есть лог pure pursuit с реального робота"))
    pursuit = [end for method, _, _, end in runs if method == "pure_pursuit"]
    report.metrics.append((bool(pursuit) and min(pursuit) < 0.15,
                           "хотя бы один прогон pure pursuit доходит до конца пути (< 15 см по одометрии)"))


def check_lab15(folder, meta, report):
    data = read(folder, "log.txt")
    report.hashes["log.txt"] = hashlib.sha256(data).hexdigest()
    lines = [line for line in data.decode("utf-8-sig").splitlines() if line.strip()]
    if len(lines) % 2:
        lines = lines[:-1]
    scans = csv_rows("\n".join(lines[0::2]).encode(), 180)
    enc_l, enc_r, gyro, t = csv_rows("\n".join(lines[1::2]).encode(), 4).T
    if len(scans) != len(t) or len(t) > 50_000:
        raise ValueError("log.txt: строки лидара и одометрии не парные или лог слишком длинный")
    plan_rows = csv_rows(read(folder, "plan.csv"), 3)
    if len(plan_rows) > 200:
        raise ValueError("plan.csv: больше 200 углов")
    plan = plan_rows[:, 1:]
    r, width = float(meta["r"]) * 100, float(meta["B"]) * 100
    ds, dt, th_gyro, th_enc = odometry(np.radians(enc_l), np.radians(enc_r), gyro, t, r, width)
    bias = gyro[t - t[0] < 3000].mean()
    still = np.abs(ds[t - t[0] < 3000]).sum() < 1
    if still:
        th_gyro = np.cumsum(np.radians((gyro - bias) / 1000) * dt)
    speed = np.divide(ds, dt, out=np.zeros_like(ds), where=dt > 0)
    rate = np.divide(np.diff(th_gyro, prepend=0), dt, out=np.zeros_like(ds), where=dt > 0)
    runs = [run_ekf_slam(scans, speed, rate, dt, plan, sign, float(meta.get("lidar_x", 0.075)) * 100)
            for sign in (-1, 1)]
    slam = max(runs, key=lambda x: (x["matched"], -(x["corner_rms_cm"] or 1e9)))
    for name, traj in (("только энкодеры", integrate(ds, th_enc)), ("энкодеры + гироскоп", integrate(ds, th_gyro)),
                       ("EKF SLAM (эталон)", slam["trajectory"][:, :2])):
        report.table.append({"траектория": name, "конец относительно старта, см": round(float(np.hypot(*traj[-1])), 1)})
    share = slam["seen"] / len(plan)
    loop = float(np.hypot(*slam["trajectory"][-1, :2]))
    rms = slam["corner_rms_cm"]
    report.metrics += [
        (share >= 0.7, f"эталонный SLAM увидел {slam['seen']} из {len(plan)} углов плана (нужно ≥ 70 %)"),
        (rms is not None and rms <= 10, f"RMS ошибки углов: {'—' if rms is None else f'{rms:.1f} см'} (порог 10 см)"),
        (loop <= 30, f"возврат на старт по эталонному SLAM: {loop:.1f} см (порог 30 см)"),
    ]
    report.notes.append(f"Углов на скан: {slam['corners_per_scan']:.1f}. Длительность лога: {(t[-1] - t[0]) / 1000:.0f} с."
                        + ("" if still else " Робот не стоял первые 3 с, смещение гироскопа не вычиталось."))


def check(lab, folder):
    folder = Path(folder)
    report = Report()
    meta = {}
    for name in LABS[lab]["required"]:
        try:
            data = read(folder, name)
            if name.endswith(".qrs"):
                with zipfile.ZipFile(io.BytesIO(data)) as z:
                    if not any(n.startswith("tree/") for n in z.namelist()):
                        raise ValueError("не проект TRIK Studio")
                report.hashes[name] = hashlib.sha256(data).hexdigest()
            elif name.endswith(".ipynb"):
                if not json.loads(data).get("cells"):
                    raise ValueError("пустой notebook")
            elif name == "submission.json":
                meta = json.loads(data)
                if not isinstance(meta, dict):
                    raise ValueError("ожидался JSON-объект")
            elif name == "report.md" and len(data) < 1500:
                raise ValueError("отчёт короче 1500 байт")
            report.completeness.append((True, name))
        except FileNotFoundError:
            report.completeness.append((False, f"{name}: нет файла"))
        except (OSError, ValueError, zipfile.BadZipFile, AttributeError) as exc:
            report.completeness.append((False, f"{name}: {exc if isinstance(exc, ValueError) else 'не читается'}"))
    video = str(meta.get("video_url", ""))
    report.completeness.append((bool(re.match(r"^https://\S+$", video)), "ссылка на видео (video_url)"))
    report.completeness.append((bool(re.match(r"^\d\d$", str(meta.get("digits", "")))), "две цифры ID (digits)"))
    try:
        (check_lab14 if lab == "lab14" else check_lab15)(folder, meta, report)
    except FileNotFoundError:
        report.metrics.append((False, "метрики не посчитаны: не хватает файлов"))
    except KeyError as exc:
        report.metrics.append((False, f"в submission.json нет поля {exc}"))
    except (OSError, ValueError, TypeError, AttributeError, np.linalg.LinAlgError) as exc:
        report.metrics.append((False, f"метрики не посчитаны: {exc if isinstance(exc, ValueError) else type(exc).__name__}"))
    return report


if __name__ == "__main__":
    result = check(sys.argv[1], sys.argv[2])
    print(result.markdown(sys.argv[1]))
    sys.exit(0 if result.passed else 1)
