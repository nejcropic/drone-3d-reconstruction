"""Interactive charts of measured trajectories."""


def write_trajectory(samples, path):
    """Write a standalone trajectory chart, preserving any existing chart."""
    html = trajectory_figure(samples).to_html(include_plotlyjs=True)
    with path.open("x", encoding="utf-8") as stream:
        stream.write(html)


def trajectory_figure(samples):
    """Plot timed Motive coordinates, with gaps at invalid samples."""
    import plotly.graph_objects as go

    times, positions = zip(*samples)
    x, y, z = zip(*(position if position is not None else (None, None, None)
                    for position in positions))
    figure = go.Figure(go.Scatter3d(
        x=x, y=y, z=z, customdata=times, name="Trajektorija",
        mode="lines+markers", marker={"size": 2}, connectgaps=False,
        hovertemplate="%{customdata:.2f} s<br>X %{x:.3f} m<br>Y %{y:.3f} m<br>Z %{z:.3f} m<extra></extra>",
    ))
    valid = [(elapsed, position) for elapsed, position in samples if position is not None]
    for label, (elapsed, (px, py, pz)) in (("Začetek", valid[0]), ("Konec", valid[-1])):
        figure.add_scatter3d(
            x=[px], y=[py], z=[pz], mode="markers", marker={"size": 6},
            name=label, hovertext=[f"{label} ({elapsed:.2f} s)"],
        )
    figure.update_layout(
        title="OptiTrack · izmerjena trajektorija",
        scene={
            "xaxis_title": "Motive X (m)", "yaxis_title": "Motive Y (m)",
            "zaxis_title": "Motive Z (m)", "aspectmode": "data",
            "camera": {"up": {"x": 0, "y": 1, "z": 0}},
        },
    )
    return figure
