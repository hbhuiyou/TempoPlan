"""Actual original microscope images; explicitly unscored without a task criterion."""
import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import time
from ablation.io import write_json,sha256
from cap.equipment import ROOT,add_pipette


def inspect(args):
    import numpy as np
    from PIL import Image
    from Data.task_registry import get_task_preset
    from Data.Evaluation.task_success_evaluator import build_task_evaluator,NoopEvaluator
    from Data.microscope_preview import camera_path_for_task
    from Server.isaaclab_env_module import create_robot_simulation_session
    from isaaclab.sensors import Camera,CameraCfg
    import omni.replicator.core as rep
    task=get_task_preset('microscope_observation')
    session=create_robot_simulation_session(task,camera_width=640,camera_height=640,
        sim_dt=1/60,create_sensor_cameras=False,enable_sensor_capture=True,use_fabric=True)
    session.sim.reset();session.robot.reset()
    paths={s.name:s.prim_path for s in session.camera_specs if s.name in {'top','main'}}
    paths['microscope']=camera_path_for_task(task)
    cameras={k:Camera(CameraCfg(prim_path=p,update_period=0,width=640,height=640,
        data_types=['rgb'],spawn=None)) for k,p in paths.items() if k!='microscope'}
    # The task-owned camera has a matrix Xform. Render its original prim
    # directly instead of rewriting that transform for an IsaacLab sensor.
    product=rep.create.render_product(paths['microscope'],(640,640))
    microscope=rep.AnnotatorRegistry.get_annotator('rgb');microscope.attach([product])
    evaluator=build_task_evaluator(task,session.sim.device)
    if not isinstance(evaluator,NoopEvaluator):raise ValueError('Task criterion changed; use the new actual evaluator')
    session.sim.reset()
    for _ in range(20):session.sim.step(render=True);session.robot.update(1/60)
    evidence={}
    for _ in range(4):session.sim.render()
    for key in paths:
        if key=='microscope':rgb=np.asarray(microscope.get_data())[...,:3].astype(np.uint8)
        else:
            camera=cameras[key];camera.update(1/60,force_recompute=True)
            rgb=camera.data.output['rgb'][0].detach().cpu().numpy()[...,:3].astype(np.uint8)
        p=args.folder/(key+'.png');Image.fromarray(rgb).save(p)
        evidence[key]={'path':str(p),'sha256':sha256(p),'camera_prim':paths[key],
            'shape':list(rgb.shape),'pixel_std':float(rgb.std())}
    record={'task':task.task_id,'utc':datetime.now(timezone.utc).isoformat(),
        'scored':False,'success':None,'evaluator_type':type(evaluator).__name__,
        'reason':'No original success criterion; actual camera inspection only.',
        'robot_command_count':0,'evaluation_start_count':0,'stabilization_physics_steps':20,
        'inspection_wall_s':time.monotonic()-args.started,'images':evidence}
    write_json(args.folder/'inspection.json',record)
    print(json.dumps({'inspection':str(args.folder/'inspection.json'),'scored':False}),flush=True)


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    p=argparse.ArgumentParser();p.add_argument('--run',required=True)
    AppLauncher.add_app_launcher_args(p);args=p.parse_args()
    args.folder=Path(args.run).resolve();args.started=time.monotonic()
    if not args.folder.is_relative_to(ROOT):raise ValueError('Output outside project')
    if (args.folder/'process.json').exists():raise FileExistsError('Unique inspection directory required')
    args.folder.mkdir(parents=True,exist_ok=True)
    write_json(args.folder/'process.json',{'pid':os.getpid(),'started_epoch':time.time()})
    write_json(args.folder/'source_manifest.json',{'generalization/microscope_probe.py':sha256(__file__)})
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args);launcher=AppLauncher(args)
    try:
        import faulthandler
        faulthandler.enable();faulthandler.dump_traceback_later(60,repeat=True)
        inspect(args);faulthandler.cancel_dump_traceback_later()
    except BaseException as exc:
        import traceback
        write_json(args.folder/'inspection_error.json',{'error':repr(exc),'traceback':traceback.format_exc()})
        traceback.print_exc()
        raise
    finally:launcher.app.close(wait_for_replicator=False)


if __name__=='__main__':main()
