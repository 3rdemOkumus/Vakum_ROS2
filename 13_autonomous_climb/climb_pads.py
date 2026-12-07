"""Purely visual 44 moving pads per side, using measured rear axle travel."""
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time

# Reuse the previously tested V0.13 pad geometry, not its drive controller.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"12_cad_gazebo"))
from track_motion import pad_pose, PAD_COUNT, PERIMETER, SIDES

MODEL="vacuum_climb"
NAMESPACE="vacuum_climb_pads"

def main():
    from gz.transport import Node
    from gz.msgs.stringmsg_pb2 import StringMsg
    from gz.msgs.marker_pb2 import Marker
    from gz.msgs.marker_v_pb2 import Marker_V
    from gz.msgs.boolean_pb2 import Boolean
    node=Node()
    lock=threading.Lock()
    stop=threading.Event()
    distances=None
    def on_state(msg):
        nonlocal distances
        try:
            x=json.loads(msg.data)
            values=tuple(float(x["belt_"+side]) for side in SIDES)
            if all(math.isfinite(v) for v in values):
                with lock: distances=values
        except (ValueError,KeyError,TypeError): pass
    if not node.subscribe(StringMsg,"/climb/state",on_state):
        return 2
    def markers(values,delete=False):
        req=Marker_V()
        if delete:
            m=req.marker.add(); m.ns=NAMESPACE; m.action=Marker.DELETE_ALL
        else:
            for index,side in enumerate(SIDES):
                for i in range(PAD_COUNT):
                    x,z,pitch=pad_pose(values[index]+i*PERIMETER/PAD_COUNT)
                    m=req.marker.add()
                    m.ns=NAMESPACE
                    m.id=1+index*PAD_COUNT+i
                    m.parent=f"{MODEL}::{side}_track"
                    m.action=Marker.ADD_MODIFY
                    m.type=Marker.BOX
                    m.pose.position.x=x; m.pose.position.z=z
                    m.pose.orientation.y=math.sin(pitch/2)
                    m.pose.orientation.w=math.cos(pitch/2)
                    m.scale.x=.017; m.scale.y=.056; m.scale.z=.003
                    for color in (m.material.ambient,m.material.diffuse):
                        color.r,color.g,color.b,color.a=.22,.23,.25,1.
        try:
            result,response=node.request("/marker_array",req,Marker_V,Boolean,120)
            return bool(result and response.data)
        except Exception:
            return False
    signal.signal(signal.SIGINT,lambda *_:stop.set())
    signal.signal(signal.SIGTERM,lambda *_:stop.set())
    last=None
    warned=False
    print("CLIMB PADS: waiting for measured wheel travel",flush=True)
    try:
        while not stop.is_set():
            with lock: snapshot=distances
            if snapshot is not None and (last is None or any(abs(a-b)>.0005 for a,b in zip(last,snapshot))):
                if markers(snapshot):
                    if last is None: print("CLIMB PADS: 88 visual pads active",flush=True)
                    last=snapshot
                elif not warned:
                    print("CLIMB PADS: waiting for GUI marker service",flush=True)
                    warned=True
            stop.wait(.1)
    finally:
        if last is not None: markers((),delete=True)
    return 0

if __name__=="__main__":
    raise SystemExit(main())
