# Bratmobile V4

This is work in progress towards true mapless navigation using insights from neuroscience and psychology. In particular:

- Elizabeth S. Spelke and Katherine D. Kinzler. Core knowledge. Developmental Science,
10:89–96, 1 2007. ISSN 1363755X. doi: 10.1111/J.1467-7687.2007.00569.X.
- [Retrosplenial cortex (Auger & Maguire, 2018)](https://www.jneurosci.org/content/jneuro/38/6/1472.full.pdf)
- [Rethinking retrosplenial cortex: Perspectives and predictions (
Andrew S. Alexander 1 5, Ryan Place 2 5, Michael J. Starrett 3 5, Elizabeth R. Chrastil 3 4 6 7, Douglas A. Nitz 2 6 7)](https://www.sciencedirect.com/science/article/pii/S0896627322010273)
- [A neural-level model of spatial memory and imagery (Andrej Bicanski, Neil Burgess)](https://pmc.ncbi.nlm.nih.gov/articles/PMC6122954/)

The navigation problem is broken down into attraction and avoidance Braitenberg behaviours, called Tasks. A supervising module, called the Configurator, can simulate sequences of Tasks to build up a plan.

## Features:
- Hybrid state-space representation
- Mapless navigation
- Pure event driven processing

## Hardware

The planner is not hardware specific but development is happening
with these components:

- [Zetabot](https://github.com/berndporr/zetabot)
- [LSM6DSOX](https://github.com/berndporr/LSM6DSOX_RPi)
- [Slamtec RPLIDAR C1](https://github.com/berndporr/c1lidar)
- OV9281 global shutter camera (see Zetabot for camera options)

## Software
### Development packages

```
sudo apt install g++ cmake libopencv-dev libboost-all-dev xorg-dev libglu1-mesa-dev libgtest-dev xauth x11-apps xfonts-base libbox2d-dev
```

### Libtorch

 - Intel architectures: Get libtorch from the [PyTorch homepage](https://pytorch.org/get-started/locally/). Create an environment variable `CMAKE_PREFIX_PATH=/path/to/libtorch` pointing to the libtorch directory.
 - ARM Debian (Raspberry PI): just do `apt install libtorch-dev` and you are all set!

### Install powersave service

The rpi5 draws too much current under load to run off the battery so we need to enable powersave:

```
sudo cp powersave.service /etc/systemd/system
sudo systemctl enable --now powersave.service
```

## Build

```
git checkout brat4target
cd brat4target
cmake .
make
```

## Running

Print out the [qr-code.pdf](qr-code.pdf) and glue it on an obstacle.

Put more obstacles in the playground.

Run (for now)

```
./reactive
```

## Credits
 - Bernd Porr
 - Giulia Lafratta
