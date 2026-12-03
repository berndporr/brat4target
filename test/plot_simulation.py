from glob import glob
import numpy as np
import matplotlib.pyplot as plt

lidar = np.loadtxt('lidar_scans/close_obst_far_target.tsv')
plt.plot(lidar[:,0],lidar[:,1],"x")

All_files = glob('/tmp/test_configur_close_obst_far_target_sim_ad_*.tsv')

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
