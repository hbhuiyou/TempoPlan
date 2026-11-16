"""Bounded Cartesian transit profiles, independent of tasks and objects."""
import math


def transit_profile(distance,speed,dt):
    if not all(map(math.isfinite,[distance,speed,dt])) or distance<0 or speed<=0 or dt<=0:
        raise ValueError('Invalid trajectory profile')
    if distance<1e-9:return [(1.,0.)]
    base=distance/speed;ramp=min(.15,base/2);duration=base+ramp
    count=max(1,math.ceil(duration/dt));rows=[]
    for i in range(count):
        elapsed=duration*(i+1)/count
        if elapsed<ramp:
            travelled=.5*speed*elapsed*elapsed/ramp
        elif elapsed<=duration-ramp:
            travelled=speed*(elapsed-ramp/2)
        else:
            travelled=distance-.5*speed*(duration-elapsed)**2/ramp
        velocity=speed*min(1.,elapsed/ramp,(duration-elapsed)/ramp)
        rows.append((min(1.,travelled/distance),max(0.,velocity)))
    return rows
