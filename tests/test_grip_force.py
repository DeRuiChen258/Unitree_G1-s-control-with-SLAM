from scripts.grip_force import longest
import numpy as np


def test_continuous_load_uses_intervals_and_does_not_bridge_gaps():
    assert longest(np.array([True,False,True]),.0025)==0.
    assert longest(np.array([True,True,False,True,True,True]),.0025)==.005
    assert longest(np.zeros(12,bool),.0025)==0.
    assert longest(np.ones(401,bool),.0025)==1.
