# The Wilson Phono Preamp Mark 1, by Belaire Electronics: MPC / MPC Sample plugin

`Wilson Phono/` is the plugin project for Akai's MPC Plugin Builder SDK. Read its README for the knobs, modes and install steps.

## Getting the finished plugin

**On GitHub (no computer setup):** push this folder to a GitHub repository. The *Build MPC plugin* workflow runs automatically. Open the run under **Actions** and download the artifact **Wilson-Phono-MPC**. Unzip it: inside is the folder `Belaire Electronics - VST - The Wilson Phono Preamp Mark 1`, which goes in `VST2 Plugins` on the MPC Sample's microSD card.

**On a computer with Python 3:**
```
git clone https://github.com/inmusic-software/mpc-plugin-builder-sdk
cp -r "Wilson Phono" mpc-plugin-builder-sdk/plugins/
cd mpc-plugin-builder-sdk
python3 tools/build.py "plugins/Wilson Phono"
```
The plugin folder lands in `plugins/Wilson Phono/build/`.
