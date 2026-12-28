"""Print the upstream camera model for spawning, optionally with fewer unused renderings.

usage: robot_description.py <xacro file> [lean]
"lean" renders the two infrared cameras, which no node of ViT-VS reads, once per simulated second instead of 90 times,
and the depth camera at 30 Hz, the rate of the colour camera, instead of 90 Hz.
"""
import subprocess
import sys
import xml.etree.ElementTree as ET


def main():
    urdf = subprocess.run(['xacro', sys.argv[1]], check=True, stdout=subprocess.PIPE).stdout.decode()
    if sys.argv[2:] == ['lean']:
        root = ET.fromstring(urdf)
        for sensor in root.iter('sensor'):
            name = sensor.get('name', '')
            if 'ired' in name:
                sensor.find('update_rate').text = '1'
            elif 'depth' in name:
                sensor.find('update_rate').text = '30'
        urdf = ET.tostring(root, encoding='unicode')
    print(urdf)


if __name__ == '__main__':
    main()
