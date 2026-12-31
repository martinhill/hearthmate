import marimo

__generated_with = "0.25.2"
app = marimo.App(width="medium")


@app.cell(hide_code=True)
def _():
    import marimo as mo
    import h5py
    import os
    import altair as alt
    import polars as pl
    from pathlib import Path
    import numpy as np
    import matplotlib.pyplot as plt
    from dotenv import load_dotenv

    # Settings from the repo's .env (template: .env.example); the environment takes precedence
    load_dotenv(mo.notebook_dir().parent / ".env")
    return Path, alt, h5py, mo, np, os, pl, plt


@app.cell(hide_code=True)
def file_selection(Path, mo, os):
    file_browser = mo.ui.file_browser(
        initial_path=Path(os.environ.get("BURNIE_DATA", "/Volumes/Burnie")),
        multiple=False,
        filetypes=[".h5"],
    )
    mo.vstack([file_browser])
    return (file_browser,)


@app.cell(hide_code=True)
def h5_data_extraction(file_browser, h5py, mo):
    burn_file = file_browser.path()
    mo.stop(burn_file is None, mo.md("Select an `.h5` burn file above to inspect."))

    with h5py.File(burn_file, "r") as h5_file:
        burn_length = h5_file["sequence_ids"].shape[0]
        combustion_times = h5_file["combustion_times"][:]
        tmp36_temps = h5_file["tmp36_temps"][:]
        vent_positions = h5_file["vent_positions"][:]
        image_frames = h5_file["mlx90640_frames"][:]

        if "optical" in h5_file and h5_file["optical/mean_frames"].shape[0] > 0:
            opt = h5_file["optical"]
            optical_data = {
                "mean_frames": opt["mean_frames"][:],
                "std_frames": opt["std_frames"][:],
                "sequence_ids": opt["sequence_ids"][:],
                "timestamps_ms": opt["timestamps_ms"][:],
                "received_unix_s": opt["received_unix_s"][:],
                "burst_durations_ms": opt["burst_durations_ms"][:],
                "burst_frames": opt["burst_frames"][:],
                "aec_values": opt["aec_values"][:],
                "agc_gains_raw": opt["agc_gains_raw"][:],
                "agc_gains": opt["agc_gains"][:],
                "sensor_yavg": opt["sensor_yavg"][:],
                "xclk_mhz": opt["xclk_mhz"][:],
                "flags": opt["flags"][:],
                "roi": opt["roi"][:],
                "rgb_bands": opt["rgb_bands"][:],
                "thermal_index": opt["thermal_index"][:],
                "thermal_sequence_ids": opt["thermal_sequence_ids"][:],
                "thermal_combustion_times": opt["thermal_combustion_times"][:],
                "thermal_vent_positions": opt["thermal_vent_positions"][:],
                "thermal_dt_s": opt["thermal_dt_s"][:],
            }
        else:
            optical_data = None

    zoom_slider = mo.ui.slider(
        start=0,
        stop=max(0, burn_length - 1),
        value=max(0, burn_length - 1),
        label="Zoom",
        full_width=True,
    )
    return (
        combustion_times,
        image_frames,
        optical_data,
        tmp36_temps,
        vent_positions,
        zoom_slider,
    )


@app.cell(hide_code=True)
def frame_filter(
    combustion_times,
    image_frames,
    np,
    tmp36_temps,
    vent_positions,
):
    even_checkerboard = np.zeros(image_frames[0].shape, dtype=bool)
    even_checkerboard[1::2, ::2] = True
    even_checkerboard[::2, 1::2] = True
    odd_checkerboard = ~even_checkerboard

    means_even = np.array([np.mean(frame[even_checkerboard]) for frame in image_frames])
    means_odd = np.array([np.mean(frame[odd_checkerboard]) for frame in image_frames])

    bad_frame_mask = np.abs(means_even - means_odd) > 10
    good_frames_mask = np.abs(means_even - means_odd) < 10
    good_frame_indices = np.where(good_frames_mask)[0]

    filtered_frames = image_frames[good_frame_indices]

    fcombustion_times = combustion_times[good_frame_indices]
    ftmp36_temps = tmp36_temps[good_frame_indices]
    fvent_positions = vent_positions[good_frame_indices]

    max_temps = np.max(filtered_frames, axis=(1, 2))
    mean_temps = np.mean(filtered_frames, axis=(1, 2))

    print(
        f"Bad frames identified and removed: {np.count_nonzero(bad_frame_mask)} "
        f"{np.where(bad_frame_mask)[0].tolist()}"
    )
    return (
        fcombustion_times,
        filtered_frames,
        ftmp36_temps,
        fvent_positions,
        good_frame_indices,
        max_temps,
        mean_temps,
    )


@app.cell(hide_code=True, expand_output=True)
def _(
    alt,
    fcombustion_times,
    ftmp36_temps,
    fvent_positions,
    max_temps,
    mean_temps,
    mo,
    pl,
    zoom_slider,
):
    _zoom_end = min(zoom_slider.value, len(fcombustion_times) - 1)
    frame_slider = mo.ui.slider(
        start=0, stop=max(0, _zoom_end), label="Frame", full_width=True
    )

    _slice_end = _zoom_end + 1
    _df = pl.DataFrame(
        {
            "time": fcombustion_times[:_slice_end],
            "pipe_temperature": ftmp36_temps[:_slice_end],
            "max_temp": max_temps[:_slice_end],
            "mean_temp": mean_temps[:_slice_end],
            "vent_position": fvent_positions[:_slice_end],
        }
    )

    _temp_chart = (
        alt.Chart(
            _df.unpivot(index="time", on=["pipe_temperature", "max_temp", "mean_temp"])
        )
        .mark_line()
        .encode(
            x=alt.X("time", title="Time (s)"),
            y=alt.Y("value", title="Temperature (°C)"),
            color=alt.Color(
                "variable",
                scale=alt.Scale(
                    domain=["pipe_temperature", "max_temp", "mean_temp"],
                    range=["tomato", "orange", "gold"],
                ),
            ),
            tooltip=["time", "value", "variable"],
        )
        .properties(title="Temperature over Time", width=900, height=250)
    )

    _vent_chart = (
        alt.Chart(_df)
        .mark_line(color="steelblue")
        .encode(
            x=alt.X("time", title="Time (s)"),
            y=alt.Y("vent_position", title="Vent Position"),
            tooltip=["time", "vent_position"],
        )
        .properties(title="Vent Position over Time", width=900, height=250)
    )

    mo.vstack(
        [
            mo.ui.altair_chart(_temp_chart),
            mo.ui.altair_chart(_vent_chart),
            zoom_slider,
        ]
    )
    return (frame_slider,)


@app.cell(hide_code=True, expand_output=True)
def optical_timeseries(
    alt,
    fcombustion_times,
    good_frame_indices,
    mo,
    np,
    optical_data,
    pl,
    zoom_slider,
):
    _view = None
    if optical_data is not None:
        _zoom_end = min(zoom_slider.value, len(good_frame_indices) - 1)
        _max_raw_idx = int(good_frame_indices[_zoom_end])
        _t_domain = [float(fcombustion_times[0]), float(fcombustion_times[_zoom_end])]

        _thermal_idx = optical_data["thermal_index"]
        _aligned_mask = (_thermal_idx >= 0) & (_thermal_idx <= _max_raw_idx)

        if not np.any(_aligned_mask):
            _first_idx = (
                int(np.min(_thermal_idx[_thermal_idx >= 0]))
                if np.any(_thermal_idx >= 0)
                else -1
            )
            _view = mo.callout(
                mo.md(
                    f"No optical frames in the current zoom window "
                    f"(thermal frames 0..{_max_raw_idx}). "
                    + (
                        f"Optical recording starts at thermal frame #{_first_idx}."
                        if _first_idx >= 0
                        else "Optical frames have no thermal alignment yet."
                    )
                ),
                kind="info",
            )
        else:
            _mean_frames = optical_data["mean_frames"][_aligned_mask]
            _std_frames = optical_data["std_frames"][_aligned_mask]
            _aec = optical_data["aec_values"][_aligned_mask].astype(np.float64)
            _agc = optical_data["agc_gains"][_aligned_mask].astype(np.float64)
            _dt_s = optical_data["thermal_dt_s"][_aligned_mask].astype(np.float64)
            _comb_t = optical_data["thermal_combustion_times"][_aligned_mask].astype(np.float64)
            # Apply sub-interval dt offset when fresh (0..60s) for smooth alignment on burn clock
            _valid_dt = np.where(
                np.isfinite(_dt_s) & (_dt_s >= 0.0) & (_dt_s <= 60.0), _dt_s, 0.0
            )
            _opt_time = _comb_t + _valid_dt

            _mean_intensity = np.mean(_mean_frames, axis=(1, 2))
            _mean_flicker = np.mean(_std_frames, axis=(1, 2))
            _max_flicker = np.max(_std_frames, axis=(1, 2))
            _rel_radiance = (
                _mean_intensity / (np.maximum(_aec, 1.0) * np.maximum(_agc, 1.0))
            ) * 1000.0

            _opt_df = pl.DataFrame(
                {
                    "time": _opt_time,
                    "mean_intensity": _mean_intensity,
                    "mean_flicker": _mean_flicker,
                    "max_flicker": _max_flicker,
                    "rel_radiance": _rel_radiance,
                    "aec_value": _aec,
                    "agc_gain": _agc,
                    "agc_gain_x10": _agc * 10.0,
                }
            )

            _x_scale = (
                alt.Scale(domain=_t_domain) if _t_domain[1] > _t_domain[0] else alt.Undefined
            )

            _intensity_chart = (
                alt.Chart(
                    _opt_df.unpivot(
                        index=["time", "aec_value", "agc_gain"],
                        on=["mean_intensity", "mean_flicker", "max_flicker"],
                    )
                )
                .mark_line()
                .encode(
                    x=alt.X("time", title="Time (s)", scale=_x_scale),
                    y=alt.Y("value", title="Intensity / Std (0–255)"),
                    color=alt.Color(
                        "variable",
                        scale=alt.Scale(
                            domain=["mean_intensity", "mean_flicker", "max_flicker"],
                            range=["#94a3b8", "#f59e0b", "#ef4444"],
                        ),
                    ),
                    tooltip=["time", "variable", "value", "aec_value", "agc_gain"],
                )
                .properties(
                    title="Optical Mean Intensity & Flame Flicker over Time",
                    width=900,
                    height=220,
                )
            )

            _radiance_chart = (
                alt.Chart(_opt_df)
                .mark_line(color="#fb923c")
                .encode(
                    x=alt.X("time", title="Time (s)", scale=_x_scale),
                    y=alt.Y(
                        "rel_radiance",
                        title="Rel. Radiance (mean / (AEC × gain) × 1000)",
                        scale=alt.Scale(type="symlog"),
                    ),
                    tooltip=["time", "rel_radiance", "mean_intensity", "aec_value", "agc_gain"],
                )
                .properties(title="Exposure-Normalized Radiance (symlog)", width=435, height=210)
            )

            _exposure_chart = (
                alt.Chart(_opt_df.unpivot(index="time", on=["aec_value", "agc_gain_x10"]))
                .mark_line()
                .encode(
                    x=alt.X("time", title="Time (s)", scale=_x_scale),
                    y=alt.Y("value", title="AEC / (AGC × 10)"),
                    color=alt.Color(
                        "variable",
                        scale=alt.Scale(
                            domain=["aec_value", "agc_gain_x10"],
                            range=["#38bdf8", "#a78bfa"],
                        ),
                    ),
                    tooltip=["time", "variable", "value"],
                )
                .properties(title="Auto-Exposure (AEC) & Gain (AGC × 10)", width=435, height=210)
            )

            _charts = [
                mo.ui.altair_chart(_intensity_chart),
                mo.hstack(
                    [mo.ui.altair_chart(_radiance_chart), mo.ui.altair_chart(_exposure_chart)]
                ),
            ]

            # Show 3-zone RGB bands whenever RGB565 band summaries are present (flag bit 4 = 0x10)
            _flags = optical_data["flags"][_aligned_mask]
            if np.any((_flags & 0x10) != 0):
                _rgb_bands = optical_data["rgb_bands"][_aligned_mask]
                _zone_names = ["Top (Secondary)", "Mid (Flame)", "Bottom (Coals)"]
                _rgb_rows = []
                for _z_idx, _z_name in enumerate(_zone_names):
                    for _ch_idx, _ch_name in enumerate(("R", "G", "B")):
                        _rgb_rows.append(
                            pl.DataFrame(
                                {
                                    "time": _opt_time,
                                    "zone": [_z_name] * len(_opt_time),
                                    "channel": [_ch_name] * len(_opt_time),
                                    "intensity": _rgb_bands[:, _z_idx, _ch_idx].astype(np.float32),
                                }
                            )
                        )
                _rgb_df = pl.concat(_rgb_rows)
                _rgb_chart = (
                    alt.Chart(_rgb_df)
                    .mark_line()
                    .encode(
                        x=alt.X("time", title="Time (s)", scale=_x_scale),
                        y=alt.Y(
                            "intensity",
                            title="Band RGB (0–255)",
                            scale=alt.Scale(domain=[0, 255]),
                        ),
                        color=alt.Color(
                            "channel",
                            scale=alt.Scale(
                                domain=["R", "G", "B"],
                                range=["#ef4444", "#22c55e", "#3b82f6"],
                            ),
                        ),
                        tooltip=["time", "zone", "channel", "intensity"],
                    )
                    .properties(width=270, height=180)
                    .facet(
                        column=alt.Column("zone", sort=_zone_names, title=None),
                        title="Firebox 3-Zone RGB Means (Top / Mid / Bottom)",
                    )
                )
                _charts.append(mo.ui.altair_chart(_rgb_chart))

            _view = mo.vstack(_charts)
    _view
    return


@app.cell(hide_code=True)
def thermal_image_explorer(
    fcombustion_times,
    filtered_frames,
    frame_slider,
    fvent_positions,
    max_temps,
    mo,
    np,
    plt,
    zoom_slider,
):
    _zoom_end = min(zoom_slider.value, len(filtered_frames) - 1)
    _min_temp = np.min(filtered_frames[: _zoom_end + 1])
    _max_temp = np.max(max_temps[: _zoom_end + 1])

    _frame = np.fliplr(filtered_frames[frame_slider.value])
    plt.close("thermal_frame")
    _fig, _ax = plt.subplots(num="thermal_frame")
    _im = _ax.imshow(_frame, cmap="hot", aspect="auto", vmin=_min_temp, vmax=_max_temp)
    _fig.colorbar(_im, ax=_ax, label="Temperature (°C)", location="bottom")
    _ax.set_title(
        f"Thermal Image at {fcombustion_times[frame_slider.value]}s, "
        f"vent {fvent_positions[frame_slider.value]:.1f}% open"
    )
    plt.tight_layout()
    _thermal_plot = mo.ui.matplotlib(_ax)

    plt.close("thermal_dist")
    _fig_dist, _ax_dist = plt.subplots(num="thermal_dist")
    _ax_dist.hist(
        _frame.flatten(), bins=50, color="steelblue", edgecolor="black", alpha=0.7
    )
    _ax_dist.set_xlabel("Temperature (°C)")
    _ax_dist.set_ylabel("Frequency")
    _ax_dist.set_title("Temperature Distribution")
    plt.tight_layout()
    _dist_plot = mo.ui.matplotlib(_ax_dist)

    mo.vstack([mo.hstack([_thermal_plot, _dist_plot]), frame_slider])
    return


@app.cell(hide_code=True)
def optical_image_explorer(
    frame_slider,
    good_frame_indices,
    mo,
    np,
    optical_data,
    plt,
    zoom_slider,
):
    _view = None
    if optical_data is not None:
        _raw_thermal_idx = int(good_frame_indices[frame_slider.value])
        _thermal_idx = optical_data["thermal_index"]
        _valid_indices = np.where(_thermal_idx >= 0)[0]
        if len(_valid_indices) == 0:
            _view = mo.callout(
                mo.md("Optical frames present, but none have thermal alignment yet."),
                kind="info",
            )
        else:
            _diffs = np.abs(_thermal_idx[_valid_indices] - _raw_thermal_idx)
            _best_pos = int(np.argmin(_diffs))
            _opt_idx = int(_valid_indices[_best_pos])
            _idx_gap = int(_diffs[_best_pos])

            if _idx_gap > 2:
                _min_opt_t = int(np.min(_thermal_idx[_valid_indices]))
                _max_opt_t = int(np.max(_thermal_idx[_valid_indices]))
                _view = mo.callout(
                    mo.md(
                        f"No optical frame near thermal frame **#{_raw_thermal_idx}** "
                        f"(optical coverage spans thermal frames **#{_min_opt_t}–#{_max_opt_t}**)."
                    ),
                    kind="info",
                )
            else:
                _zoom_end = min(zoom_slider.value, len(good_frame_indices) - 1)
                _max_raw_idx = int(good_frame_indices[_zoom_end])
                _window_mask = (_thermal_idx >= 0) & (_thermal_idx <= _max_raw_idx)
                _window_std = (
                    optical_data["std_frames"][_window_mask]
                    if np.any(_window_mask)
                    else optical_data["std_frames"]
                )
                _flicker_vmax = max(5.0, float(np.percentile(_window_std, 99)))

                _mean_frame = optical_data["mean_frames"][_opt_idx]
                _std_frame = optical_data["std_frames"][_opt_idx]
                _aec = int(optical_data["aec_values"][_opt_idx])
                _agc = float(optical_data["agc_gains"][_opt_idx])
                _seq = int(optical_data["sequence_ids"][_opt_idx])
                _b_frames = int(optical_data["burst_frames"][_opt_idx])
                _b_ms = int(optical_data["burst_durations_ms"][_opt_idx])
                _roi = optical_data["roi"][_opt_idx].tolist()
                _dt = float(optical_data["thermal_dt_s"][_opt_idx])
                _rgb = optical_data["rgb_bands"][_opt_idx]
                _rel_rad = (float(np.mean(_mean_frame)) / (max(_aec, 1) * max(_agc, 1.0))) * 1000.0

                plt.close("optical_mean")
                _fig_mean, _ax_mean = plt.subplots(num="optical_mean")
                _im_mean = _ax_mean.imshow(
                    _mean_frame, cmap="gray", aspect="auto", vmin=0.0, vmax=255.0
                )
                _ax_mean.axhline(7.5, color="gold", linestyle="--", linewidth=0.8, alpha=0.6)
                _ax_mean.axhline(15.5, color="gold", linestyle="--", linewidth=0.8, alpha=0.6)
                _fig_mean.colorbar(
                    _im_mean, ax=_ax_mean, label="Luminance (0–255)", location="bottom"
                )
                _ax_mean.set_title(f"Optical Mean (seq #{_seq}, AEC={_aec}, gain={_agc:.2f}×)")
                plt.tight_layout()
                _mean_plot = mo.ui.matplotlib(_ax_mean)

                plt.close("optical_flicker")
                _fig_std, _ax_std = plt.subplots(num="optical_flicker")
                _im_std = _ax_std.imshow(
                    _std_frame, cmap="inferno", aspect="auto", vmin=0.0, vmax=_flicker_vmax
                )
                _fig_std.colorbar(
                    _im_std, ax=_ax_std, label="Temporal Std / Flicker", location="bottom"
                )
                _ax_std.set_title(
                    f"Flame Flicker (mean={float(np.mean(_std_frame)):.2f}, "
                    f"max={float(np.max(_std_frame)):.2f})"
                )
                plt.tight_layout()
                _flicker_plot = mo.ui.matplotlib(_ax_std)

                _dt_str = f"{_dt:+.2f}s" if np.isfinite(_dt) else "n/a"
                _meta_md = mo.md(
                    f"**Optical Frame `#{_opt_idx}`** "
                    f"(matched to thermal `#{int(_thermal_idx[_opt_idx])}`, "
                    f"Δidx={_idx_gap}, Δt={_dt_str}) — "
                    f"Burst: `{_b_frames}f / {_b_ms} ms` · Rel. Radiance: `{_rel_rad:.2f}` · "
                    f"ROI: `{_roi}` · "
                    f"RGB Top `{_rgb[0].tolist()}` / Mid `{_rgb[1].tolist()}` / "
                    f"Bot `{_rgb[2].tolist()}`"
                )

                _view = mo.vstack([_meta_md, mo.hstack([_mean_plot, _flicker_plot])])
    _view
    return


if __name__ == "__main__":
    app.run()
