"""Plot and record one signed Doosan force component via the GetToolForce service."""
import argparse
import csv
import logging
import math
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import rclpy
from dsr_msgs2.srv import GetToolForce
from rclpy.signals import SignalHandlerOptions


def now():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frame", required=True, choices=("base", "tool"))
    parser.add_argument("--service", default="/dsr01/dsr_controller2/aux_control/get_tool_force")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parents[2] / "logs" / "fz_monitor")
    args = parser.parse_args()

    folder = args.output / (datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + args.frame)
    folder.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(filename=folder / "events.log", level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    logging.info("start service=%s frame=%s target_hz=5 timeout_s=1", args.service, args.frame)
    print(f"기록 폴더: {folder}", flush=True)
    csv_path = folder / "force.csv"
    ref = 0 if args.frame == "base" else 1
    axis_label = f"{args.frame.capitalize()} Fz (N)"
    recent = deque()
    received = 0
    pending = None
    last_status = ""
    started = time.monotonic()
    sent = started
    next_request = started
    late = False
    node = None
    timer = None
    figure = None

    with csv_path.open("w", newline="", buffering=1) as file:
        writer = csv.writer(file)
        writer.writerow(("local_time", "elapsed_s", "frame", "fz_N", "request_ms", "status"))

        def record(t, value, status, latency=None):
            nonlocal last_status, received
            elapsed = t - started
            writer.writerow((now(), f"{elapsed:.4f}", args.frame,
                             "" if value is None else f"{value:.6f}",
                             "" if latency is None else f"{latency * 1000:.1f}", status))
            recent.append((elapsed, math.nan if value is None else value))
            if value is not None:
                received += 1
            if status != last_status:
                logging.info("%s at %.3f s", status, elapsed)
                last_status = status

        try:
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("fz_viewer_" + str(time.time_ns()))
            client = node.create_client(GetToolForce, args.service)
            figure, axes = plt.subplots(figsize=(9, 4.5), layout="constrained")
            figure.canvas.manager.set_window_title(f"Force monitor | {args.frame}")
            axes.set(xlabel="Elapsed time (s)", ylabel=axis_label, xlim=(0, 30), ylim=(-1, 1))
            axes.grid(alpha=.25)
            line, = axes.plot([], [], color="#146986", linewidth=1.5, marker=".", markersize=3)
            title = axes.set_title(f"{axis_label}  |  Waiting for service")

            def tick():
                nonlocal pending, sent, next_request, late
                try:
                    rclpy.spin_once(node, timeout_sec=0)
                    t = time.monotonic()
                    if pending is not None:
                        age = t - sent
                        if age > 1 and not late:
                            record(t, None, "response_delayed", age)
                            late = True
                        if pending.done():
                            try:
                                reply = pending.result()
                                val = float(reply.tool_force[2]) if reply and reply.success else math.nan
                                if math.isfinite(val) and not late:
                                    record(t, val, "ok", age)
                                else:
                                    record(t, None, "late_reply" if late else "invalid_reply", age)
                            except Exception as error:
                                logging.warning("service response: %s", error)
                                record(t, None, "service_error", age)
                            pending = None
                        elif late and not client.service_is_ready():
                            pending.cancel()
                            pending = None
                    if pending is None and t >= next_request:
                        next_request = t + 0.2
                        if client.service_is_ready():
                            sent, late = t, False
                            pending = client.call_async(GetToolForce.Request(ref=ref))
                        elif last_status != "waiting_for_service":
                            record(t, None, "waiting_for_service")
                    elapsed = t - started
                    while recent and recent[0][0] < elapsed - 30:
                        recent.popleft()
                    xs = [point[0] for point in recent]
                    ys = [point[1] for point in recent]
                    line.set_data(xs, ys)
                    axes.set_xlim(max(0, elapsed - 30), max(30, elapsed))
                    valid = [v for v in ys if math.isfinite(v)]
                    if valid:
                        lo, hi = min(valid), max(valid)
                        margin = max(.25, (hi - lo) * .12)
                        axes.set_ylim(lo - margin, hi + margin)
                    label = f"{ys[-1]:+.2f} N" if ys and math.isfinite(ys[-1]) else last_status or "waiting"
                    title.set_text(f"{axis_label}  |  {label}  |  {received} samples")
                    figure.canvas.draw_idle()
                except Exception:
                    logging.exception("monitor stopped")
                    plt.close(figure)

            timer = figure.canvas.new_timer(interval=50)
            timer.add_callback(tick)
            timer.start()
            plt.show()
        except KeyboardInterrupt:
            logging.info("user interrupt")
        except Exception:
            logging.exception("startup or display failed")
            raise
        finally:
            if timer is not None:
                timer.stop()
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if figure is not None:
                plt.close(figure)
            logging.info("end samples=%d", received)
    if received:
        from matplotlib.figure import Figure
        with csv_path.open() as saved:
            rows = list(csv.DictReader(saved))
        snapshot = Figure(figsize=(10, 4), layout="constrained")
        ax = snapshot.subplots()
        ax.plot([float(row["elapsed_s"]) for row in rows],
                [float(row["fz_N"]) if row["fz_N"] else math.nan for row in rows],
                color="#146986", linewidth=1, marker=".", markersize=2)
        ax.set(title=f"{axis_label} | {received} samples", xlabel="Elapsed time (s)", ylabel=axis_label)
        ax.grid(alpha=.25)
        snapshot.savefig(folder / "force.png", dpi=140)
    print(f"{received} samples | {folder}", flush=True)


if __name__ == "__main__":
    main()
