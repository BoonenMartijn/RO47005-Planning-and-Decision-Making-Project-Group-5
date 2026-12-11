"""
Problem: mobilePanda.urdf detection doesn't work if outside -5,+5 region. 
Solution: This script make a copy of that robot but allows for bigger region.
"""

import os
import robotmodels

LIMIT = 20  # new limit in meters

def make_big_robot_urdf():
    # find the original robot file
    original_folder = os.path.join(os.path.dirname(robotmodels.__file__), "mobilePanda")
    with open(os.path.join(original_folder, "urdf", "mobilePanda.urdf")) as f:
        text = f.read()
        
    # change the limits
    old = 'lower="-5" upper="5"'
    assert text.count(old) == 3, "mobilePanda.urdf is not what we expected"
    text = text.replace(old, f'lower="-{LIMIT}" upper="{LIMIT}"')
    text = text.replace('filename="../meshes/', f'filename="{original_folder}/meshes/')

    # save the copy next to this script and return its full path
    new_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mobilePanda_big.urdf")
    with open(new_file, "w") as f:
        f.write(text)
    return new_file
