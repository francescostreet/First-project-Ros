"""Replay project.bag offline and plot GPS-aided vehicle odometry."""
import argparse
import io
import subprocess
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from rosbags.highlevel import AnyReader

FRONT = "/swiftnav/front/gps_pose"
STARTS = [1574431772.153121948, 1574431910.043894, 1574432019.849450]


def read_bag(path):
    speed, gps = [], []
    with AnyReader([path]) as bag:
        duration = bag.duration / 1e9
        print(f"Recording: {duration:.3f} s")
        for conn in bag.connections:
            zeros = 0
            for _, _, raw in bag.messages(connections=[conn]):
                msg = bag.deserialize(raw, conn.msgtype)
                stamp = msg.header.stamp
                t = stamp.sec + stamp.nanosec * 1e-9
                if conn.topic == "/speedsteer":
                    speed.append((t, msg.point.x, msg.point.y))
                elif conn.topic.endswith("/gps_pose"):
                    zeros += msg.longitude == 0
                    if conn.topic == FRONT:
                        gps.append((t, msg.latitude, msg.longitude, msg.altitude, msg.status.status))
            n = conn.msgcount
            print(f"{conn.topic}: {n}, {n/duration:.2f} Hz",
                  f"({zeros} zero longitude)" if conn.topic.endswith("/gps_pose") else "")
    return np.array(speed).T, np.array(gps).T


def project(lat, lon, alt):
    # Assignment ellipsoid and first accepted fix as the ENU origin.
    a, b = 6378137., 6356752.
    e2 = 1 - (b / a)**2
    p, l = np.deg2rad(lat), np.deg2rad(lon)
    n = a / np.sqrt(1 - e2 * np.sin(p)**2)
    xyz = np.array([(n + alt) * np.cos(p) * np.cos(l),
                    (n + alt) * np.cos(p) * np.sin(l),
                    (n * (1 - e2) + alt) * np.sin(p)])
    sp, cp = np.sin(p[0]), np.cos(p[0])
    sl, cl = np.sin(l[0]), np.cos(l[0])
    return np.array([[-sl, cl, 0], [-sp * cl, -sp * sl, cp]]) @ (xyz - xyz[:, :1])


def integrate(t, steering, kmh, yaw):
    """Independently verify the C++ bicycle model at the launch defaults."""
    dt = np.diff(t, prepend=t[0])
    speed = kmh / 3.6
    omega = speed * np.tan(np.deg2rad(steering / 32.0)) / 1.765
    turn = omega * dt
    end = yaw + np.cumsum(turn)
    mid = end - turn / 2
    dx = speed * dt * np.cos(mid)
    dy = speed * dt * np.sin(mid)
    arc = np.abs(omega) > 0.01
    radius = speed[arc] / omega[arc]
    start = end[arc] - turn[arc]
    dx[arc] = radius * (np.sin(end[arc]) - np.sin(start))
    dy[arc] = radius * (np.cos(start) - np.cos(end[arc]))
    return np.cumsum([dx, dy], axis=1)


def replay(executable, t, steer, kmh, yaw, stamps, gps):
    """Send time-ordered vehicle and projected GPS samples to the C++ driver."""
    events = np.vstack((np.column_stack((t, np.zeros_like(t), steer, kmh)),
                        np.column_stack((stamps, np.ones_like(stamps), gps.T))))
    stream = io.StringIO()
    stream.write(f"{yaw:.15g}\n")
    np.savetxt(stream, events[events[:, 0].argsort(kind="stable")], fmt="%.9f %d %.14g %.14g")
    result = subprocess.run([str(executable.resolve())], input=stream.getvalue(),
                            stdout=subprocess.PIPE, text=True, check=True)
    rows = np.loadtxt(io.StringIO(result.stdout))
    if rows.shape != (len(t), 5) or not np.isfinite(rows).all():
        raise ValueError("Invalid C++ replay output")
    return rows[:, :2].T, rows[:, 2:4].T


def analyze(path, executable):
    (t, steer, kmh), (u, lat, lon, alt, status) = read_bag(path)
    if not (np.isfinite([t, steer, kmh]).all() and np.all(np.diff(t) > 0)
            and np.all(np.diff(u) > 0) and t[0] <= u[0] and u[-1] <= t[-1]):
        raise ValueError("Expected finite telemetry and ordered, overlapping header stamps")
    ok = (np.isfinite([lat, lon, alt]).all(axis=0) & (status >= 0)
          & (abs(lat) <= 90) & (abs(lon) <= 180) & (lon != 0))
    gps = project(lat[ok], lon[ok], alt[ok])
    stamps = u[ok]
    i = np.flatnonzero(np.hypot(*gps) >= 10)[0]
    yaw = np.arctan2(gps[1, i], gps[0, i])
    dr = integrate(t, steer, kmh, yaw)
    raw, aided = replay(executable, t, steer, kmh, yaw, stamps, gps)
    np.testing.assert_allclose(raw, dr, atol=1e-4, rtol=0)
    np.testing.assert_allclose(np.hypot(*np.diff(raw)), np.hypot(*np.diff(aided)), atol=1e-8)
    sampled = np.array([np.interp(stamps, t, axis) for axis in aided])
    aided_error = np.hypot(*(sampled - gps))
    print(f"GPS course aided: median {np.median(aided_error):.2f}, "
          f"95th percentile {np.percentile(aided_error, 95):.2f}, "
          f"max {aided_error.max():.2f}, final {aided_error[-1]:.2f} m")
    # Leave initial heading acquisition intact. Withhold the last 5 s of
    # subsequent 20 s periods and score only the omitted valid fixes.
    elapsed = stamps - t[0]
    withheld = (elapsed >= 20) & (elapsed % 20 >= 15)
    _, sparse = replay(executable, t, steer, kmh, yaw, stamps[~withheld], gps[:, ~withheld])
    predictions = np.array([np.interp(stamps[withheld], t, axis) for axis in sparse])
    hidden_error = np.hypot(*(predictions - gps[:, withheld]))
    print(f"Withheld {withheld.sum()} fixes: median {np.median(hidden_error):.2f}, "
          f"95th percentile {np.percentile(hidden_error, 95):.2f} m")
    delta = np.diff(gps, axis=1)
    ds = np.hypot(*delta)
    gaps = np.diff(np.flatnonzero(ok)) > 1
    print(f"Origin: {lat[ok][0]}, {lon[ok][0]}, {alt[ok][0]}; yaw: {yaw:.12f} rad")
    print(f"GPS endpoint displacement: {np.hypot(*gps[:, -1]):.2f} m")
    print(f"Speed mean/max: {kmh.mean():.2f}/{kmh.max():.2f} km/h")
    print(f"GPS: {ok.sum()} ({ok.mean():.2%}), {gaps.sum()} gaps, "
          f"{ds.sum():.1f} m with chords, {ds[~gaps].sum():.1f} m without")
    print(f"Integrated speed: {np.dot(kmh[1:] / 3.6, np.diff(t)):.1f} m")
    # All accepted fixes, without emulating ROS ApproximateTime queueing.
    sectors = np.searchsorted(STARTS[1:], stamps, side="left")
    for j, start in enumerate(STARTS):
        mask = sectors == j
        elapsed = stamps[mask][-1] - start
        distance = ds[mask[1:]].sum()
        print(f"Window {j+1}: {elapsed:.2f} s, {distance:.1f} m, {distance/elapsed:.2f} m/s")
    trace = np.full((2, len(u)), np.nan)
    trace[:, ok] = gps
    residual = np.full(len(u), np.nan)
    residual[ok] = aided_error
    return t - t[0], steer, kmh, u - t[0], trace, aided, residual


def plot(t, steer, kmh, u, gps, aided, residual):
    out = Path(__file__).resolve().parents[1] / "docs" / "images"
    out.mkdir(parents=True, exist_ok=True)
    red, blue, ink = "#BD481E", "#0068AD", "#19364A"
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#ADBDC6", "axes.labelcolor": ink,
                         "axes.grid": True, "axes.axisbelow": True, "grid.color": "#E3EAEE",
                         "font.size": 11, "text.color": ink, "legend.frameon": False})
    green = "#007769"
    fig = plt.figure(figsize=(11, 6.4), layout="constrained")
    grid = fig.add_gridspec(2, 2, width_ratios=[1, 1.18], height_ratios=[1.5, 1])
    track = fig.add_subplot(grid[:, 0])
    detail = fig.add_subplot(grid[0, 1])
    series = fig.add_subplot(grid[1, 1])
    for ax in (track, detail):
        ax.plot(*gps, color=red, lw=2.8, label="Front GPS")
        ax.plot(*aided, color=green, lw=1.8, ls="--", label="GPS course aided")
        ax.set(aspect="equal", xlabel="East (m)", ylabel="North (m)")
    track.set_title("Full circuit", loc="left", weight="bold")
    track.scatter(0, 0, c=ink, s=48, ec="white", zorder=4)
    track.legend(loc="lower right", fontsize=10)
    gaps = np.flatnonzero(np.diff(np.isfinite(residual))).reshape(-1, 2)
    start, stop = max(gaps, key=lambda pair: pair[1] - pair[0])
    center = gps[:, [start, stop + 1]].mean(axis=1)
    detail.set(xlim=center[0] + np.array([-85, 85]), ylim=center[1] + np.array([-45, 45]))
    detail.set_title("Longest GPS gap · {:.1f} s between fixes".format(u[stop+1]-u[start]),
                     loc="left", weight="bold")
    detail.scatter(*gps[:, [start, stop + 1]], color=red, s=45, zorder=5, ec="white")
    series.plot(u, residual, color=green, lw=1.6)
    for start, stop in gaps:
        series.axvspan(u[start], u[stop + 1], color="#C9D3DC", alpha=.65)
    series.set(xlim=(0, t[-1]), ylim=(0, None), ylabel="Separation (m)", xlabel="Time (s)")
    series.set_title("Distance to front GPS", loc="left", weight="bold")
    fig.savefig(out / "course.png", dpi=200)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(10, 6), sharex=True, layout="constrained")
    axes[0].plot(t, kmh, color=ink, lw=1.6)
    axes[1].plot(t, steer, color=blue, lw=1.2)
    axes[2].set_title("GPS-aided odometry vs front GPS", loc="left")
    axes[2].plot(u, residual, color=green, lw=1.8)
    for ax, label in zip(axes, ["Speed (km/h)", "Steering wheel (°)", "Separation (m)"]):
        ax.set_ylabel(label)
        ax.set_xlim(0, t[-1])
        for start, stop in gaps:
            ax.axvspan(u[start], u[stop + 1], color="#C9D3DC", alpha=.65)
    axes[-1].set_xlabel("Time from first vehicle sample (s)")
    fig.savefig(out / "telemetry.png", dpi=180)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--replay", type=Path, default=Path("build/replay"))
    args = parser.parse_args()
    plot(*analyze(args.bag, args.replay))
