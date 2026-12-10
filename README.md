# RO47005 PDM Project – Group 5

Motion planning project using [gym_envs_urdf](https://github.com/maxspahn/gym_envs_urdf) (PyBullet).

## Setup (Ubuntu)

1. Install conda ([Miniforge](https://github.com/conda-forge/miniforge)) if you don't have it:
   ```bash
   wget https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh
   bash Miniforge3-Linux-x86_64.sh   # answer "yes" to initialize, then reopen the terminal
   ```

2. Create the environment:
   ```bash
   conda create -n pdm python=3.10
   conda activate pdm
   conda install -c conda-forge pybullet
   pip install urdfenvs
   ```

3. Clone this repo and run the example:
   ```bash
   git clone <this-repo-url>
   cd RO47005-Planning-and-Decision-Making-Project-Group-5
   python example.py
   ```
   A PyBullet window should open with the Albert mobile manipulator driving to a goal.

## Usage

Activate the environment every time you open a new terminal:
```bash
conda activate pdm
```

## Notes

- Don't install packages with `sudo pip` or `--break-system-packages`; always use the `pdm` env.
- Missing module error? `pip install <module>` inside the `pdm` env.
- Examples and docs: see the `examples/` folder of [gym_envs_urdf](https://github.com/maxspahn/gym_envs_urdf).