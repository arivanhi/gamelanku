"""Pure-Python trajectory interpolation, shared by Fusion and ROS playback."""
import bisect

def sample_motion(clip, elapsed):
    """Return position/velocity arrays in clip joint order; clamp at endpoints."""
    frames=clip['keyframes']; times=[f['time_s'] for f in frames]
    if elapsed<=times[0]: return list(frames[0]['positions']),[0.0]*len(clip['joint_names'])
    if elapsed>=times[-1]: return list(frames[-1]['positions']),[0.0]*len(clip['joint_names'])
    index=bisect.bisect_right(times,elapsed)-1
    a,b=frames[index:index+2]; duration=b['time_s']-a['time_s']
    u=(elapsed-a['time_s'])/duration
    mode=b.get('interpolation','quintic')
    if mode=='hammer_down':
        # Accelerate toward contact; the head does not ease to a stop in air.
        s=u*u; ds=2*u/duration
    elif mode=='hammer_rebound':
        # Immediate change of direction at impact, then slow while lifting.
        s=1-(1-u)**2; ds=2*(1-u)/duration
    else:
        s=10*u**3-15*u**4+6*u**5
        ds=(30*u*u-60*u**3+30*u**4)/duration
    return ([x+(y-x)*s for x,y in zip(a['positions'],b['positions'])],
            [(y-x)*ds for x,y in zip(a['positions'],b['positions'])])
