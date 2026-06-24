from dash import Dash, html, dcc, Output, Input, ClientsideFunction
from dash.exceptions import PreventUpdate
import plotly.graph_objs as go
import io
import re
import argparse
import os


app = Dash(__name__)

# File tailing state
_log_file_handle = None
_log_file_position = 0
_pitch_point_count = 0
_air_density_point_count = 0

# Try to open log file if provided
def _open_log():
    global _log_file_handle, _log_file_position
    if LOG_PATH and os.path.exists(LOG_PATH):
        try:
            _log_file_handle = open(LOG_PATH, 'r', encoding='utf-8', errors='ignore')
            # start at current end so we only read new lines
            _log_file_handle.seek(0, io.SEEK_END)
            _log_file_position = _log_file_handle.tell()
        except Exception:
            _log_file_handle = None
            _log_file_position = 0


def _parse_graph_line(line: str):
    """Parse a single GRAPH telemetry line.
    Returns a dict with all graphed telemetry fields, or None.
    """
    line = line.strip()
    if not line:
        return None
    if not re.match(r'^GRAPH\s*:', line, re.IGNORECASE):
        return None

    num = r'([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)'

    m_pos = re.search(
        r'POSITION\s+FROM\s+PAD\s*:\s*\(\s*'
        + num + r'\s*,\s*'
        + num + r'\s*,\s*'
        + num + r'\s*\)',
        line,
        re.IGNORECASE,
    )
    if not m_pos:
        return None

    m_pitch = re.search(
        r'TARGET\s+PITCH\s*:\s*' + num
        + r'.*?CURRENT\s+PITCH\s*:\s*' + num,
        line,
        re.IGNORECASE,
    )

    m_density = re.search(
        r'AIR\s+DENSITY\s*:\s*' + num,
        line,
        re.IGNORECASE,
    )
    m_horizontal_speed = re.search(
        r'HORIZONTAL\s+SPEED\s*:\s*' + num,
        line,
        re.IGNORECASE,
    )
    m_flaps = re.search(
        r'FRONT\s+FLAP\s*:\s*' + num
        + r'.*?BACK\s+FLAP\s*:\s*' + num,
        line,
        re.IGNORECASE,
    )
    m_tuner = re.search(
        r'TUNER\s+POSITION\s*:\s*' + num
        + r'.*?TUNER\s+DELTAPOSITION\s*:\s*' + num
        + r'.*?TUNER\s+DELTADELTAPOSITION\s*:\s*' + num
        + r'.*?TUNER\s+DELTADELTADELTAPOSITION\s*:\s*' + num,
        line,
        re.IGNORECASE,
    )

    m_zero_velocity = re.search(
        r'TUNER\s+POSITIONATZEROVELOCITY\s*:\s*(?:' + num + r'|NONE)',
        line,
        re.IGNORECASE,
    )
    m_xtuner = re.search(
        r'XTUNER\s+TARGETPOSITION\s*:\s*' + num
        + r'.*?XTUNER\s+POSITION\s*:\s*' + num
        + r'.*?XTUNER\s+DELTAPOSITION\s*:\s*' + num
        + r'.*?XTUNER\s+DELTADELTAPOSITION\s*:\s*' + num
        + r'.*?XTUNER\s+DELTADELTADELTAPOSITION\s*:\s*' + num,
        line,
        re.IGNORECASE,
    )

    m_xtuner_zero_velocity = re.search(
        r'XTUNER\s+POSITIONATZEROVELOCITY\s*:\s*(?:' + num + r'|NONE)',
        line,
        re.IGNORECASE,
    )
    m_heading = re.search(
        r'HEADING\s*:\s*' + num
        + r'.*?TARGET\s+HEADING\s*:\s*' + num,
        line,
        re.IGNORECASE,
    )
    m_heading_zero_velocity = re.search(
        r'HEADING\s+POSITIONATZEROVELOCITY\s*:\s*(?:' + num + r'|NONE)',
        line,
        re.IGNORECASE,
    )

    try:
        pad_x = float(m_pos.group(1))
        altitude = float(m_pos.group(2))
        pad_z = float(m_pos.group(3))
        target = float(m_pitch.group(1)) if m_pitch else None
        current = float(m_pitch.group(2)) if m_pitch else None
        density = float(m_density.group(1)) if m_density else None
        horizontal_speed = float(m_horizontal_speed.group(1)) if m_horizontal_speed else None
        front_flap = float(m_flaps.group(1)) if m_flaps else None
        back_flap = float(m_flaps.group(2)) if m_flaps else None
        tuner_position = float(m_tuner.group(1)) if m_tuner else None
        tuner_delta_position = float(m_tuner.group(2)) if m_tuner else None
        tuner_delta_delta_position = float(m_tuner.group(3)) if m_tuner else None
        tuner_delta_delta_delta_position = float(m_tuner.group(4)) if m_tuner else None
        position_at_zero_velocity = (
            float(m_zero_velocity.group(1)) if m_zero_velocity and m_zero_velocity.group(1) else None
        )
        xtuner_target_position = float(m_xtuner.group(1)) if m_xtuner else None
        xtuner_position = float(m_xtuner.group(2)) if m_xtuner else None
        xtuner_delta_position = float(m_xtuner.group(3)) if m_xtuner else None
        xtuner_delta_delta_position = float(m_xtuner.group(4)) if m_xtuner else None
        xtuner_delta_delta_delta_position = float(m_xtuner.group(5)) if m_xtuner else None
        xtuner_position_at_zero_velocity = (
            float(m_xtuner_zero_velocity.group(1)) if m_xtuner_zero_velocity and m_xtuner_zero_velocity.group(1) else None
        )
        heading = float(m_heading.group(1)) if m_heading else None
        target_heading = float(m_heading.group(2)) if m_heading else None
        heading_position_at_zero_velocity = (
            float(m_heading_zero_velocity.group(1)) if m_heading_zero_velocity and m_heading_zero_velocity.group(1) else None
        )
        # Plot pad-relative coordinates with altitude on the vertical axis.
        return {
            'coords': (pad_x, pad_z, altitude),
            'target_pitch': target,
            'current_pitch': current,
            'air_density': density,
            'horizontal_speed': horizontal_speed,
            'front_flap': front_flap,
            'back_flap': back_flap,
            'tuner_position': tuner_position,
            'tuner_delta_position': tuner_delta_position,
            'tuner_delta_delta_position': tuner_delta_delta_position,
            'tuner_delta_delta_delta_position': tuner_delta_delta_delta_position,
            'position_at_zero_velocity': position_at_zero_velocity,
            'xtuner_target_position': xtuner_target_position,
            'xtuner_position': xtuner_position,
            'xtuner_delta_position': xtuner_delta_position,
            'xtuner_delta_delta_position': xtuner_delta_delta_position,
            'xtuner_delta_delta_delta_position': xtuner_delta_delta_delta_position,
            'xtuner_position_at_zero_velocity': xtuner_position_at_zero_velocity,
            'heading': heading,
            'target_heading': target_heading,
            'heading_position_at_zero_velocity': heading_position_at_zero_velocity,
        }
    except Exception:
        return None


# Parse command-line arguments: log file path, latitude, longitude
def _parse_args():
    parser = argparse.ArgumentParser(description="Dash real-time 3D stream")
    parser.add_argument('--log', '-l', type=str, required=False, help='Path to log file')
    parser.add_argument('--lat', type=float, required=False, help='Latitude')
    parser.add_argument('--lon', type=float, required=False, help='Longitude')
    parser.add_argument('--altitude', '--alt', type=float, required=False, help='Base altitude for z-axis sizing')
    return parser.parse_args()

_ARGS = _parse_args()
LOG_PATH = _ARGS.log
LATITUDE = _ARGS.lat
LONGITUDE = _ARGS.lon
ALTITUDE = _ARGS.altitude

if LOG_PATH:
    # Make the path absolute for clarity
    LOG_PATH = os.path.abspath(LOG_PATH)

print(f"Starting dash with log={LOG_PATH}, lat={LATITUDE}, lon={LONGITUDE}")


def _initial_figure():
    default_half_span = 500.0
    center_x = 0.0
    center_y = 0.0
    x_range = [center_x - default_half_span, center_x + default_half_span]
    y_range = [center_y - default_half_span, center_y + default_half_span]
    if ALTITUDE is not None:
        z_range = [0.0, ALTITUDE + 500.0]
    else:
        z_range = [0.0, 300.0]

    traces = [
        go.Scatter3d(
            x=[], y=[], z=[],
            mode='markers',
            marker=dict(size=4, color='blue', opacity=0.8)
        )
    ]
    traces.append(go.Scatter3d(
        x=[0], y=[0], z=[0],
        mode='markers',
        marker=dict(size=8, color='red', symbol='circle'),
        name='Pad'
    ))

    fig = go.Figure(data=traces)
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        scene=dict(
            bgcolor='white',
            xaxis=dict(range=x_range, backgroundcolor='white', title='Pad X (m)'),
            yaxis=dict(range=y_range, backgroundcolor='white', title='Pad Z (m)'),
            zaxis=dict(range=z_range, autorange=False, backgroundcolor='white', type='linear'),
            zaxis_title='Altitude (m)',
        ),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=0, r=0, b=0, t=0)
    )
    return fig


def _initial_pitch_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Target Pitch', line=dict(color='orange', dash='dash')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Current Pitch', line=dict(color='steelblue')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Predicted Pitch at Zero Velocity', line=dict(color='magenta', dash='dot')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='Pitch (°)',
        legend=dict(orientation='h', yanchor='bottom', y=1.02, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


def _initial_air_density_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Air Density', line=dict(color='green')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='Air Density (kg/m³)',
        legend=dict(orientation='h', yanchor='top', y=-0.25, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


def _initial_horizontal_speed_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Horizontal Speed', line=dict(color='crimson')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='Horizontal Speed (m/s)',
        legend=dict(orientation='h', yanchor='top', y=-0.25, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


def _initial_flap_angles_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Front Flap Angle', line=dict(color='darkorange')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Back Flap Angle', line=dict(color='teal')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='Flap Angle (deg)',
        legend=dict(orientation='h', yanchor='bottom', y=1.02, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


def _initial_tuner_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='DeltaPosition', line=dict(color='tomato')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='DeltaDeltaPosition', line=dict(color='forestgreen')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='DeltaDeltaDeltaPosition', line=dict(color='purple')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='Tuner Value',
        legend=dict(orientation='h', yanchor='top', y=-0.25, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


def _initial_xtuner_position_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Target Position', line=dict(color='orange', dash='dash')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Current Position', line=dict(color='steelblue')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Predicted Position at Zero Velocity', line=dict(color='magenta', dash='dot')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='X Position (m)',
        legend=dict(orientation='h', yanchor='bottom', y=1.02, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


def _initial_xtuner_state_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='DeltaPosition', line=dict(color='tomato')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='DeltaDeltaPosition', line=dict(color='forestgreen')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='DeltaDeltaDeltaPosition', line=dict(color='purple')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='XTuner Value',
        legend=dict(orientation='h', yanchor='top', y=-0.25, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


def _initial_heading_figure():
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Target Heading', line=dict(color='orange', dash='dash')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Current Heading', line=dict(color='steelblue')))
    fig.add_trace(go.Scatter(x=[], y=[], mode='lines', name='Predicted Heading at Zero Velocity', line=dict(color='magenta', dash='dot')))
    fig.update_layout(
        template='plotly_white',
        uirevision='constant',
        xaxis_title='Time (0.1s intervals)',
        yaxis_title='Heading (°)',
        legend=dict(orientation='h', yanchor='bottom', y=1.02, xanchor='left', x=0),
        paper_bgcolor='white',
        plot_bgcolor='white',
        margin=dict(l=40, r=20, b=40, t=30),
    )
    return fig


_details_style = {
    'border': '1px solid #ccc',
    'borderRadius': '6px',
    'marginTop': '16px',
    'padding': '4px 12px 12px 12px',
    'backgroundColor': 'white',
}
_summary_style = {
    'cursor': 'pointer',
    'fontSize': '1.2em',
    'fontWeight': '600',
    'color': '#333',
    'padding': '8px 0',
    'userSelect': 'none',
}

app.layout = html.Div([
    html.H1("Real-time 3D Stream", style={'textAlign': 'center', 'color': '#333'}),

    html.Details([
        html.Summary("3D Trajectory", style=_summary_style),
        dcc.Graph(id='live-graph-3d', style={'height': '80vh'}, figure=_initial_figure()),
    ], open=True, style=_details_style),

    html.Details([
        html.Summary("Pitch over Time", style=_summary_style),
        dcc.Graph(id='pitch-graph', style={'height': '40vh'}, figure=_initial_pitch_figure()),
    ], open=True, style=_details_style),

    html.Details([
        html.Summary("Heading over Time", style=_summary_style),
        dcc.Graph(id='heading-graph', style={'height': '40vh'}, figure=_initial_heading_figure()),
    ], open=True, style=_details_style),

    html.Details([
        html.Summary("XTuner Position over Time", style=_summary_style),
        dcc.Graph(id='xtuner-position-graph', style={'height': '40vh'}, figure=_initial_xtuner_position_figure()),
    ], open=True, style=_details_style),
    html.Details([
        html.Summary("Pitch Tuner State", style=_summary_style),
        dcc.Graph(id='tuner-graph', style={'height': '35vh'}, figure=_initial_tuner_figure()),
    ], open=True, style=_details_style),

    html.Details([
        html.Summary("XTuner State", style=_summary_style),
        dcc.Graph(id='xtuner-state-graph', style={'height': '35vh'}, figure=_initial_xtuner_state_figure()),
    ], open=True, style=_details_style),

    html.Details([
        html.Summary("Air Density over Time", style=_summary_style),
        dcc.Graph(id='air-density-graph', style={'height': '30vh'}, figure=_initial_air_density_figure()),
    ], open=True, style=_details_style),

    html.Details([
        html.Summary("Horizontal Speed over Time", style=_summary_style),
        dcc.Graph(id='horizontal-speed-graph', style={'height': '30vh'}, figure=_initial_horizontal_speed_figure()),
    ], open=True, style=_details_style),

    html.Details([
        html.Summary("Front/Back Flap Angles", style=_summary_style),
        dcc.Graph(id='flap-angles-graph', style={'height': '30vh'}, figure=_initial_flap_angles_figure()),
    ], open=True, style=_details_style),

    dcc.Interval(
        id='graph-update',
        interval=500,
        n_intervals=0
    ),

    html.Div(id='zoom-sync-dummy', style={'display': 'none'}),
], style={'backgroundColor': '#f5f5f5', 'padding': '20px'})

@app.callback(
    [Output('live-graph-3d', 'extendData'),
     Output('pitch-graph', 'extendData'),
     Output('air-density-graph', 'extendData'),
     Output('horizontal-speed-graph', 'extendData'),
     Output('flap-angles-graph', 'extendData'),
     Output('heading-graph', 'extendData'),
     Output('tuner-graph', 'extendData'),
     Output('xtuner-position-graph', 'extendData'),
     Output('xtuner-state-graph', 'extendData')],
    [Input('graph-update', 'n_intervals')]
)
def update_graph(n):
    global _log_file_handle, _log_file_position, _pitch_point_count
    new_x, new_y, new_z = [], [], []
    new_t, new_target_pitch, new_current_pitch = [], [], []
    new_position_at_zero_velocity = []
    new_density_t, new_density = [], []
    new_horizontal_speed_t, new_horizontal_speed = [], []
    new_flap_t, new_front_flap, new_back_flap = [], [], []
    new_heading_t, new_heading, new_target_heading = [], [], []
    new_heading_position_at_zero_velocity = []
    new_tuner_t = []
    new_tuner_delta_position = []
    new_tuner_delta_delta_position, new_tuner_delta_delta_delta_position = [], []
    new_xtuner_t = []
    new_xtuner_target_position, new_xtuner_position = [], []
    new_xtuner_position_at_zero_velocity = []
    new_xtuner_delta_position = []
    new_xtuner_delta_delta_position, new_xtuner_delta_delta_delta_position = [], []

    if LOG_PATH:
        if _log_file_handle is None:
            _open_log()
        if _log_file_handle:
            try:
                _log_file_handle.seek(_log_file_position)
                new_lines = _log_file_handle.read().splitlines()
                _log_file_position = _log_file_handle.tell()
                # Join lines that are split mid-number (continuation line starts with digits)
                joined = []
                for line in new_lines:
                    if joined and re.match(r'^[0-9]', line.strip()):
                        joined[-1] = joined[-1] + line.strip()
                    else:
                        joined.append(line)
                for line in joined:
                    point = _parse_graph_line(line)
                    if point:
                        sample_t = _pitch_point_count
                        x, y, z = point['coords']
                        new_x.append(x)
                        new_y.append(y)
                        new_z.append(z)

                        if point['target_pitch'] is not None and point['current_pitch'] is not None:
                            new_t.append(sample_t)
                            new_target_pitch.append(point['target_pitch'])
                            new_current_pitch.append(point['current_pitch'])
                            new_position_at_zero_velocity.append(point['position_at_zero_velocity'])

                        if point['air_density'] is not None:
                            new_density_t.append(sample_t)
                            new_density.append(point['air_density'])

                        if point['horizontal_speed'] is not None:
                            new_horizontal_speed_t.append(sample_t)
                            new_horizontal_speed.append(point['horizontal_speed'])

                        if point['front_flap'] is not None and point['back_flap'] is not None:
                            new_flap_t.append(sample_t)
                            new_front_flap.append(point['front_flap'])
                            new_back_flap.append(point['back_flap'])

                        if point['heading'] is not None and point['target_heading'] is not None:
                            new_heading_t.append(sample_t)
                            new_heading.append(point['heading'])
                            new_target_heading.append(point['target_heading'])
                            new_heading_position_at_zero_velocity.append(point['heading_position_at_zero_velocity'])

                        if point['tuner_delta_position'] is not None:
                            new_tuner_t.append(sample_t)
                            new_tuner_delta_position.append(point['tuner_delta_position'])
                            new_tuner_delta_delta_position.append(point['tuner_delta_delta_position'])
                            new_tuner_delta_delta_delta_position.append(point['tuner_delta_delta_delta_position'])

                        if point['xtuner_target_position'] is not None:
                            new_xtuner_t.append(sample_t)
                            new_xtuner_target_position.append(point['xtuner_target_position'])
                            new_xtuner_position.append(point['xtuner_position'])
                            new_xtuner_position_at_zero_velocity.append(point['xtuner_position_at_zero_velocity'])
                            new_xtuner_delta_position.append(point['xtuner_delta_position'])
                            new_xtuner_delta_delta_position.append(point['xtuner_delta_delta_position'])
                            new_xtuner_delta_delta_delta_position.append(point['xtuner_delta_delta_delta_position'])

                        _pitch_point_count += 1
            except Exception:
                pass

    has_3d = bool(new_x)
    has_pitch = bool(new_t)
    has_density = bool(new_density_t)
    has_horizontal_speed = bool(new_horizontal_speed_t)
    has_flaps = bool(new_flap_t)
    has_heading = bool(new_heading_t)
    has_tuner = bool(new_tuner_t)
    has_xtuner = bool(new_xtuner_t)

    if not has_3d and not has_pitch and not has_density and not has_horizontal_speed and not has_flaps and not has_heading and not has_tuner and not has_xtuner:
        raise PreventUpdate

    # extendData format: (new data dict, trace indices, max total points)
    extend_3d = ({'x': [new_x], 'y': [new_y], 'z': [new_z]}, [0], 500) if has_3d else None
    extend_pitch = (
        {
            'x': [new_t, new_t, new_t],
            'y': [new_target_pitch, new_current_pitch, new_position_at_zero_velocity],
        },
        [0, 1, 2],
        2000
    ) if has_pitch else None
    extend_density = (
        {'x': [new_density_t], 'y': [new_density]},
        [0],
        2000
    ) if has_density else None
    extend_horizontal_speed = (
        {'x': [new_horizontal_speed_t], 'y': [new_horizontal_speed]},
        [0],
        2000
    ) if has_horizontal_speed else None
    extend_flaps = (
        {'x': [new_flap_t, new_flap_t], 'y': [new_front_flap, new_back_flap]},
        [0, 1],
        2000
    ) if has_flaps else None
    extend_heading = (
        {
            'x': [new_heading_t, new_heading_t, new_heading_t],
            'y': [new_target_heading, new_heading, new_heading_position_at_zero_velocity],
        },
        [0, 1, 2],
        2000
    ) if has_heading else None
    extend_tuner = (
        {
            'x': [new_tuner_t, new_tuner_t, new_tuner_t],
            'y': [
                new_tuner_delta_position,
                new_tuner_delta_delta_position,
                new_tuner_delta_delta_delta_position,
            ],
        },
        [0, 1, 2],
        2000
    ) if has_tuner else None
    extend_xtuner_position = (
        {
            'x': [new_xtuner_t, new_xtuner_t, new_xtuner_t],
            'y': [new_xtuner_target_position, new_xtuner_position, new_xtuner_position_at_zero_velocity],
        },
        [0, 1, 2],
        2000
    ) if has_xtuner else None
    extend_xtuner_state = (
        {
            'x': [new_xtuner_t, new_xtuner_t, new_xtuner_t],
            'y': [
                new_xtuner_delta_position,
                new_xtuner_delta_delta_position,
                new_xtuner_delta_delta_delta_position,
            ],
        },
        [0, 1, 2],
        2000
    ) if has_xtuner else None

    # Dash requires non-None for each output; use no-update sentinel when nothing to add
    from dash import no_update
    return (extend_3d if extend_3d is not None else no_update,
            extend_pitch if extend_pitch is not None else no_update,
            extend_density if extend_density is not None else no_update,
            extend_horizontal_speed if extend_horizontal_speed is not None else no_update,
            extend_flaps if extend_flaps is not None else no_update,
            extend_heading if extend_heading is not None else no_update,
            extend_tuner if extend_tuner is not None else no_update,
            extend_xtuner_position if extend_xtuner_position is not None else no_update,
            extend_xtuner_state if extend_xtuner_state is not None else no_update)

_TIME_GRAPH_IDS = [
    'pitch-graph',
    'tuner-graph',
    'xtuner-position-graph',
    'xtuner-state-graph',
    'heading-graph',
    'air-density-graph',
    'horizontal-speed-graph',
    'flap-angles-graph',
]

# Keep the x-axis (time) zoom/pan in sync across all time-series graphs so they
# stay easy to compare. Implemented in assets/zoom_sync.js (client-side, no
# Python round-trip) so it doesn't fight with the extendData streaming updates.
app.clientside_callback(
    ClientsideFunction(namespace='zoomSync', function_name='sync'),
    Output('zoom-sync-dummy', 'children'),
    [Input(graph_id, 'relayoutData') for graph_id in _TIME_GRAPH_IDS],
)

if __name__ == '__main__':
    app.run(debug=True, threaded=True)