from glob import glob
import numpy as np
import matplotlib.pyplot as plt

lidar = np.loadtxt('/tmp/plan2avoid_obstacle_drive_to_target_bodies.svg')
plt.plot(lidar[:,0],lidar[:,1],"x")

All_files = glob('/tmp/plan2avoid_obstacle_drive_to_target_*.tsv')

for file in All_files:

    print(file)
    d = np.loadtxt(file)
    if d.ndim == 2:
        x = d[:,0]
        y = d[:,1]

    plt.plot(x,y, label=file)
    plt.tight_layout()

plt.legend(loc=0)
plt.show()
