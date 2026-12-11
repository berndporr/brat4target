from glob import glob
import numpy as np
import matplotlib.pyplot as plt

def plotTree(topic):
    bodies = '/tmp/'+topic+'_bodies.tsv'
    print("Bodies:",bodies)
    lidar = np.loadtxt(bodies)
    plt.plot(lidar[:,0],lidar[:,1],"x")
    files = glob('/tmp/tree_'+topic+'*.tsv')
    for file in files:
        print(file)
        d = np.loadtxt(file)
        if d.ndim == 2:
            x = d[:,0]
            y = d[:,1]
        plt.plot(x,y, label=file)
        plt.tight_layout()
    plt.legend(loc=0)

plotTree('far_obst_far_target_left')
plt.figure()
plotTree('far_obst_culdesac_far_target_left')
plt.show()
