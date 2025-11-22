import gradio as gr
import numpy as np
from pathlib import Path
import pandas as pd
import sys

BASE = Path(__file__).resolve().parents[1]
sys.path.append((BASE / 'src').as_posix())

from src.simulation import run_simulation
from src.visualization import save_gif
from src.utils import OutputsDir


def run_ui(num_vehicles: int, highway_length: int, random_seed: int, ego_start_lane: int, ego_goal_lane: int):
    sim = run_simulation(highway_length=float(highway_length),
                         num_vehicles=int(num_vehicles),
                         random_seed=int(random_seed),
                         ego_start_lane=int(ego_start_lane),
                         ego_goal_lane=int(ego_goal_lane))

    gif_path = save_gif(sim['frames'], fps=10)

    csv_path = (OutputsDir / 'ego_trajectory.csv')
    df = pd.DataFrame({
        't': sim['times'],
        'x': sim['ego_xy'][:, 0] if len(sim['ego_xy']) > 0 else [],
        'y': sim['ego_xy'][:, 1] if len(sim['ego_xy']) > 0 else [],
        'lane_index': sim['ego_lane'],
        'speed': sim['ego_speed'],
        'behavior': sim['behavior']
    })
    df.to_csv(csv_path, index=False)

    image_path = None
    if sim['frames']:
        image_path = (OutputsDir / 'global_view_last.png')
        sim['frames'][-1].save(image_path)

    debug = {
        'start_node': sim['start_node'],
        'goal_node': sim['goal_node'],
        'global_path_len': len(sim['global_path_nodes']) if sim['global_path_nodes'] else 0,
        'final_state': {
            'x': float(sim['ego_xy'][-1, 0]) if len(sim['ego_xy']) > 0 else None,
            'y': float(sim['ego_xy'][-1, 1]) if len(sim['ego_xy']) > 0 else None,
            'lane': float(sim['ego_lane'][-1]) if len(sim['ego_lane']) > 0 else None,
            'speed': float(sim['ego_speed'][-1]) if len(sim['ego_speed']) > 0 else None,
        },
        'steps': int(len(sim['times'])),
    }

    return image_path.as_posix() if image_path else None, gif_path, csv_path.as_posix(), debug


def build_interface():
    with gr.Blocks(title='Highway Motion Planning') as demo:
        gr.Markdown("## 🚗 Highway Motion Planning – Global + Lattice + FSM + Bicycle Model")
        with gr.Row():
            num_vehicles = gr.Slider(0, 50, value=20, step=1, label='Number of vehicles')
            highway_length = gr.Slider(100, 1200, value=500, step=10, label='Highway length (m)')
            random_seed = gr.Slider(0, 100, value=0, step=1, label='Random seed')
        with gr.Row():
            ego_start_lane = gr.Dropdown(choices=[0, 1, 2], value=1, label='Ego start lane')
            ego_goal_lane = gr.Dropdown(choices=[0, 1, 2], value=2, label='Ego goal lane')

        run_btn = gr.Button('Run Simulation', variant='primary')

        global_img = gr.Image(type='filepath', label='Global View (last frame)')
        gif_out = gr.Image(type='filepath', label='GIF Animation')
        csv_out = gr.File(label='Trajectory CSV')
        debug_out = gr.JSON(label='Debug Info')

        run_btn.click(run_ui, inputs=[num_vehicles, highway_length, random_seed, ego_start_lane, ego_goal_lane], outputs=[global_img, gif_out, csv_out, debug_out])

        gr.Examples(
            examples=[
                [15, 500, 0, 1, 2],
                [30, 800, 42, 0, 2],
                [5, 600, 7, 2, 0],
            ],
            inputs=[num_vehicles, highway_length, random_seed, ego_start_lane, ego_goal_lane],
        )
    return demo


if __name__ == '__main__':
    demo = build_interface()
    demo.launch(server_name='0.0.0.0', server_port=7860, share=True)
