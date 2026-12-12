"""Play an individual or fleet JSBSim replay in an interactive 3D view."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from time import monotonic

import numpy as np


@dataclass(frozen=True)
class ReplayTrack:
    drone_id: int
    model: str
    times: np.ndarray
    reference: np.ndarray
    actual: np.ndarray
    attitude_deg: np.ndarray | None


def load_tracks(path, drone_id=None):
    report = json.loads(path.read_text())
    schema = report["schema"]
    if schema == "swarmtraj-jsbsim-individual-replay-v1":
        rows = [report]
    elif schema == "swarmtraj-jsbsim-fleet-replay-v1":
        rows = report["aircraft_replays"]
    else:
        raise ValueError(f"unsupported replay schema: {schema}")
    models = {binding["drone_id"]: binding["model"] for binding in report.get("aircraft_bindings", [])}
    tracks = []
    for row in rows:
        identifier = row["drone_id"]
        if drone_id is not None and drone_id != identifier:
            continue
        trace = row["trace"]
        times = np.array([sample["time_s"] for sample in trace], dtype=float)
        reference = np.array([sample["reference_xyz_m"] for sample in trace], dtype=float)
        actual = np.array([[sample[key] for key in ("x_m", "y_m", "altitude_m")] for sample in trace], dtype=float)
        if (len(times) < 2 or not np.isfinite(times).all() or np.any(np.diff(times) <= 0)
                or reference.shape != actual.shape
                or not np.isfinite(reference).all() or not np.isfinite(actual).all()):
            raise ValueError(f"invalid position or time samples for aircraft {identifier}")
        angles = ("bank_deg", "pitch_deg", "heading_deg")
        attitude = None
        if any("pitch_deg" in sample or "heading_deg" in sample for sample in trace):
            attitude = np.array([[sample[key] for key in angles] for sample in trace], dtype=float)
            if not np.isfinite(attitude).all():
                raise ValueError(f"invalid attitude samples for aircraft {identifier}")
        tracks.append(ReplayTrack(identifier, models.get(identifier, report.get("aircraft", "")),
                                  times, reference, actual, attitude))
    if not tracks:
        raise ValueError("the report contains no matching aircraft")
    if any(not np.array_equal(track.times, tracks[0].times) for track in tracks[1:]):
        raise ValueError("fleet replay samples must share one clock")
    return tracks


def body_to_world(vertices, attitude_deg):
    """Rotate forward-right-down body vertices into north-east-up plot offsets."""
    roll, pitch, heading = np.deg2rad(attitude_deg)
    cr, cp, ch = np.cos((roll, pitch, heading))
    sr, sp, sh = np.sin((roll, pitch, heading))
    rotation = np.array([
        [ch * cp, ch * sp * sr - sh * cr, ch * sp * cr + sh * sr],
        [sh * cp, sh * sp * sr + ch * cr, sh * sp * cr - ch * sr],
        [sp, -cp * sr, -cp * cr],
    ])
    return vertices @ rotation.T


def silhouette(model):
    # Stylized outlines in body coordinates, each with a unit half-span.
    if model.lower() == "x8":
        outline = [(0.55, 0), (-0.10, 1), (-0.34, 1), (-0.23, 0.26), (-0.36, 0)]
    else:
        outline = [(0.70, 0), (0.32, 0.07), (0.19, 1), (-0.04, 1),
                   (-0.12, 0.08), (-0.51, 0.27), (-0.62, 0.27), (-0.69, 0)]
    vertices = outline + [(x, -y) for x, y in outline[-2:0:-1]]
    return np.column_stack((vertices, np.zeros(len(vertices))))


def create_view(tracks, speed, close_up=False):
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, Slider
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    times = tracks[0].times
    fig = plt.figure(figsize=(11, 8))
    view = fig.add_axes((0.07, 0.22, 0.86, 0.71), projection="3d")
    view.set(xlabel="Nord (m)", ylabel="Est (m)", zlabel="Altitude (m)")
    view.view_init(elev=27, azim=-60)
    points = np.concatenate([path for track in tracks for path in (track.actual, track.reference)])
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    ranges = np.ptp(points, axis=0)
    spans = np.maximum(ranges, 0.30 * max(float(ranges.max()), 1.))
    span = 1.12 * spans
    global_size = 0.03 * spans.max()

    def frame(midpoint, extent):
        bounds = np.array([midpoint - extent / 2, midpoint + extent / 2]).T
        view.set(xlim=bounds[0], ylim=bounds[1], zlim=bounds[2])

    fig.suptitle("Rejeu JSBSim · trajectoire demandée et vol simulé")
    colors = plt.colormaps["tab10"].colors
    errors = np.array([np.linalg.norm(track.actual - track.reference, axis=1) for track in tracks])
    peak_track, peak_sample = np.unravel_index(np.argmax(errors), errors.shape)
    artists = []
    for index, track in enumerate(tracks):
        color = colors[index % len(colors)]
        label = f"{track.drone_id} {track.model}".strip()
        reference_color = "#9c5700" if len(tracks) == 1 else color
        planned, = view.plot(*track.reference.T, "--", color=reference_color, alpha=0.8, label=f"{label} · demandée")
        flown, = view.plot(*track.actual.T, "-", color=color, label=f"{label} · simulée")
        gap, = view.plot([], [], [], "-", color=color, linewidth=1.5)
        if track.attitude_deg is None:
            marker, = view.plot([], [], [], "o", color=color, markeredgecolor="black")
        else:
            initial = body_to_world(silhouette(track.model) * global_size, track.attitude_deg[0]) + track.actual[0]
            marker = Poly3DCollection([initial], facecolors=[color], edgecolors="black", linewidths=0.7)
            view.add_collection3d(marker)
        artists.append((planned, flown, marker, gap, silhouette(track.model)))
    view.legend(loc="upper left", fontsize="small", ncols=2 if len(tracks) > 2 else 1)

    status = fig.text(0.13, 0.19, "")
    poses = "Silhouettes agrandies"
    if any(track.attitude_deg is None for track in tracks):
        poses += " · points pour les traces sans attitude complète"
    fig.text(0.13, 0.022, poses, fontsize="small")
    slider = Slider(fig.add_axes((0.15, 0.115, 0.70, 0.035)), "Temps (s)", times[0], times[-1],
                    valinit=times[0], valfmt="%.2f")
    play = Button(fig.add_axes((0.15, 0.054, 0.21, 0.046)), "Lecture")
    peak = Button(fig.add_axes((0.40, 0.054, 0.27, 0.046)), "Écart maximal")
    camera = Button(fig.add_axes((0.71, 0.054, 0.25, 0.046)), "")
    timer = fig.canvas.new_timer(interval=40)
    started_at = None
    start_time = times[0]

    def update(time_s):
        index = min(int(np.searchsorted(times, time_s)), len(times) - 1)
        size = global_size
        if close_up:
            track = tracks[peak_track]
            midpoint = (track.reference[index] + track.actual[index]) / 2
            width = max(60., 2 * errors[peak_track, index])
            frame(midpoint, np.full(3, width))
            size = width * 0.045
        for i, (track, (planned, flown, marker, gap, outline)) in enumerate(zip(tracks, artists, strict=True)):
            visible = not close_up or i == peak_track
            for artist in (planned, flown, marker, gap):
                artist.set_visible(visible)
            if not visible:
                continue
            if close_up:
                for artist, path in ((planned, track.reference), (flown, track.actual)):
                    within = np.all(np.abs(path - midpoint) <= width / 2, axis=1)
                    artist.set_data_3d(*np.where(within[:, None], path, np.nan).T)
            actual = track.actual[index]
            gap.set_data_3d(*np.stack([track.reference[index], actual]).T)
            if track.attitude_deg is None:
                marker.set_data_3d(*actual[:, None])
            else:
                marker.set_verts([body_to_world(outline * size, track.attitude_deg[index]) + actual])
        selected = tracks[peak_track] if close_up or len(tracks) == 1 else None
        suffix = ""
        if selected is not None and selected.attitude_deg is not None:
            roll, pitch, heading = selected.attitude_deg[index]
            suffix = f" · roulis {roll:.1f}° · tangage {pitch:.1f}° · cap {heading:.1f}°"
        error = errors[peak_track, index] if selected is not None else errors[:, index].max()
        label = "écart 3D" if selected is not None else "écart 3D maximal"
        status.set_text(f"t = {times[index]:.2f} s · {label} {error:.2f} m{suffix}")
        fig.canvas.draw_idle()

    def stop():
        nonlocal started_at
        started_at = None
        timer.stop()
        play.label.set_text("Lecture")

    def tick():
        if started_at is not None:
            time_s = min(start_time + (monotonic() - started_at) * speed, times[-1])
            slider.set_val(time_s)
            if time_s >= times[-1]:
                stop()

    def toggle(_event):
        nonlocal started_at, start_time
        if started_at is not None:
            stop()
        else:
            start_time = slider.val if slider.val < times[-1] else times[0]
            started_at = monotonic()
            play.label.set_text("Pause")
            timer.start()
        fig.canvas.draw_idle()

    def jump_to_peak(_event):
        stop()
        slider.set_val(times[peak_sample])

    def pause_on_seek(event):
        if event.inaxes is slider.ax and started_at is not None:
            stop()
            fig.canvas.draw_idle()

    def update_camera():
        camera.label.set_text("Vue d'ensemble" if close_up else f"Suivre · {tracks[peak_track].drone_id}")
        view.set_box_aspect((1, 1, 1) if close_up else tuple(span))
        if not close_up:
            frame(center, span)
            for track, (planned, flown, *_rest) in zip(tracks, artists, strict=True):
                planned.set_data_3d(*track.reference.T)
                flown.set_data_3d(*track.actual.T)
        update(slider.val)

    def toggle_camera(_event):
        nonlocal close_up
        close_up = not close_up
        update_camera()

    timer.add_callback(tick)
    play.on_clicked(toggle)
    peak.on_clicked(jump_to_peak)
    camera.on_clicked(toggle_camera)
    peak.label.set_text(f"Écart maximal · {tracks[peak_track].drone_id}")
    slider.on_changed(update)
    fig.canvas.mpl_connect("button_press_event", pause_on_seek)
    fig.canvas.mpl_connect("close_event", lambda _event: stop())
    # Keep widget and timer references for the lifetime of the view.
    fig._replay_controls = (slider, play, peak, camera, timer)
    update_camera()
    return fig, jump_to_peak


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay", type=Path, help="Individual or fleet replay.json")
    parser.add_argument("--drone-id", type=int, help="Show only this aircraft")
    parser.add_argument("--speed", type=float, default=4., help="Playback speed multiplier (default 4)")
    parser.add_argument("--close-up", action="store_true", help="Follow the aircraft with the greatest tracking error")
    parser.add_argument("--snapshot", type=Path, help="Save a PNG at peak tracking error without opening a window")
    args = parser.parse_args(argv)
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be finite and positive")
    try:
        tracks = load_tracks(args.replay, args.drone_id)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
    if args.snapshot:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, jump_to_peak = create_view(tracks, args.speed, args.close_up)
    if args.snapshot:
        jump_to_peak(None)
        fig.savefig(args.snapshot, dpi=140)
        plt.close(fig)
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
