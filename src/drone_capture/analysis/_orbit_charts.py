"""Render standalone vector charts from orbit report data."""

from dataclasses import dataclass
from xml.sax.saxutils import escape


_COLORS = ("#0072b2", "#b64900", "#007a5a", "#a44892", "#756000", "#5a5ad8", "#a22e2e", "#227c89")


@dataclass(frozen=True)
class _Trace:
    color: str
    points: list[tuple[float, float] | None]
    dashed: bool = False


def _panel(traces, x_range, y_range, *, top, width, height, x_label, y_label):
    left = 78
    x0, x1 = x_range
    y0, y1 = y_range
    parts = []
    for step in range(6):
        fraction = step / 5
        x, y = left + fraction * width, top + (1 - fraction) * height
        parts.extend((
            f'<path d="M{x:.2f} {top}v{height} M{left} {y:.2f}h{width}" stroke="#d6dee5"/>',
            f'<text x="{x:.2f}" y="{top + height + 19}" text-anchor="middle">{x0 + fraction*(x1-x0):.3g}</text>',
            f'<text x="{left - 8}" y="{y + 4:.2f}" text-anchor="end">{y0 + fraction*(y1-y0):.3g}</text>',
        ))
    parts.extend((
        f'<rect x="{left}" y="{top}" width="{width}" height="{height}" fill="none" stroke="#8092a2"/>',
        f'<text x="{left + width / 2}" y="{top + height + 39}" text-anchor="middle">{x_label}</text>',
        f'<text transform="translate(19 {top + height / 2}) rotate(-90)" text-anchor="middle">{y_label}</text>',
    ))
    for trace in traces:
        commands = []
        start = True
        for point in trace.points:
            if point is None:
                start = True
                continue
            x = left + (point[0] - x0) / (x1 - x0) * width
            y = top + (y1 - point[1]) / (y1 - y0) * height
            if start:
                parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2.2" fill="{trace.color}"/>')
            commands.append(f'{"M" if start else "L"}{x:.2f} {y:.2f}')
            start = False
        style = ' stroke-dasharray="6 4"' if trace.dashed else ""
        parts.append(f'<path d="{" ".join(commands)}" fill="none" stroke="{trace.color}" '
                     f'stroke-width="2"{style}/>')
    return parts


def _write_chart(path, title, note, panels, reports, legend_top):
    height = legend_top + 25 * len(reports) + 20
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="700" height="{height}" viewBox="0 0 700 {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="system-ui,sans-serif" font-size="13" fill="#192b3d">',
        f'<text x="34" y="32" font-size="21" font-weight="600">{title}</text>',
        f'<text x="34" y="54">{note}</text>',
        *panels,
    ]
    for index, report in enumerate(reports):
        y = legend_top + index * 25
        color = _COLORS[index % len(_COLORS)]
        parts.extend((f'<path d="M78 {y}h23" stroke="{color}" stroke-width="3"/>',
                      f'<text x="110" y="{y + 4}">{escape(report.source.name)}</text>'))
    path.write_text("\n".join([*parts, "</g>", "</svg>"]), encoding="utf-8")


def write_orbit_charts(output, reports) -> None:
    trajectory, errors, yaw, positions = [], [], [], []
    for index, report in enumerate(reports):
        color = _COLORS[index % len(_COLORS)]
        refs = [(sample.reference[0], sample.reference[2]) for sample in report.samples]
        measured = [(sample.position[0], sample.position[2]) if sample.position is not None else None
                    for sample in report.samples]
        positions.extend(refs + [point for point in measured if point is not None])
        trajectory.extend((_Trace(color, refs, dashed=True), _Trace(color, measured)))
        errors.append(_Trace(color, [(sample.elapsed, sample.position_error * 1000)
                                     if sample.position_error is not None else None for sample in report.samples]))
        yaw.append(_Trace(color, [(sample.elapsed, sample.yaw_error)
                                  if sample.yaw_error is not None else None for sample in report.samples]))

    xs, zs = zip(*positions)
    x_center, z_center = (min(xs) + max(xs)) / 2, (min(zs) + max(zs)) / 2
    span = max(max(xs) - min(xs), max(zs) - min(zs)) * 0.55 or 0.5
    top_view = _panel(trajectory, (x_center - span, x_center + span), (z_center - span, z_center + span),
                      top=76, width=530, height=530, x_label="X (m)", y_label="Z (m)")
    _write_chart(output / "trajectory_xz.svg", "Pot obleta v ravnini XZ",
                 "Črtkano: zapisana referenca · polna črta: izmerjena pot", top_view, reports, 670)

    time_range = (0, max(report.samples[-1].elapsed for report in reports))
    panels = []
    for traces, top, label in ((errors, 76, "Odmik položaja (mm)"), (yaw, 319, "Napaka zasuka (°)")):
        maximum = max((point[1] for trace in traces for point in trace.points if point is not None), default=0)
        panels.extend(_panel(traces, time_range, (0, maximum * 1.05 or 1), top=top, width=580, height=175,
                             x_label="Čas obleta (s)", y_label=label))
    _write_chart(output / "errors_over_time.svg", "Napake sledenja skozi čas",
                 "Vrzeli na krivulji označujejo neveljavno sledenje v dnevniku.", panels, reports, 551)
