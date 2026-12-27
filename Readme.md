# Lidar-Fill-State-ESP32

With this esp32c6 programm and a lidar-sensor you can measure the fill state of a container.

![The Dashboard](./readme_assets/Dashboard.png)

The programm uses the measurement of the lidar to crate a sheet (e.g. 8x8 points) and uses it to cut the 3D-model in half. It then shows then volume/weight of the lower half.

## Required Hardware

⚠️ TODO: Fill

## Connecting the Hardware

⚠️ TODO: Fill

## Setting up the system

When first transfering the programm to the esp32c6 it will start by initializing the flash for file storage. This can take ~1m.

Afterwards the programm will start in "AccessPointMode". In this mode the esp32 will open an access point. You cann connect to this wifi with the password "12345678". Once connected you can access the website of the esp32 by opening the ip address in the browser (e.g. http://192.168.178.11).

When on the website click on the cog icon to enter the settings view:

![How to go to the settings](./readme_assets/Open_Settings.png)

![Settings View](./readme_assets/Settings_View.png)

On the settings view you must upload a glb with a mesh that represents your container and fill out the form.

### Requirements for the glb

The glb is used for the calculations on how much the container is filled. The glb need the following requirements to work:

- Needs a closed (watertight) mesh that represents the container.
	- The name of this mesh is needed on the settings page.
- Needs a camera at the position the lidar will be sitting.
	- The name of this camera will be needed on the settings page.
	- The Field-Of-View of the camera must match the FoV of the lidar sensor
	- If the aspect ratio of the lidar is not 1:1 you can add a custom property to the camera named "aspectRatio" (will be used as vertical_fov = horizontal_fov * aspectRatio).
- Must be smaller than 2Mib. Should be smaller than 1.5Mib to keep room for history data and logs.
- Cannot be compressed
- Material (Textures) can be added to the glb and will be displayed
	- If you include a Material with the name `ContentMaterial` this material will be used for the fill content

Here is an example of a 3d model that works from blender:

![Blender example](./readme_assets/Blender_Example.png)

|Color|Description|
|-|-|
|Green|The name of the container mesh. This is needed for the settings formular.|
|Red|The name of the lidar camera. This is needed for the settings formular.|
|Orange|The Fov of the camera must be the same as the lidar.|
|Violett|The AspectRatio of the lidar.|

After the 3D-model is uploaded the and the settings form is filled and saved you need to press the "System neustarten" button to restart the system. After the restart it will try to connect to the entered wifi. After its connected successfully (led turns green) you can access the website of the device under the address [http://lidar-fill-state.local](lidar-fill-state.local) or [http://lidar-fill-state](lidar-fill-state). This will work on a pc but can fail on smartphones. In this case look up the ip address on your router and access this instead.

### Reentering the access point mode

If the esp32 isn't able to connect to the entered wifi after the restart you can force it to return to the access point mode by holding the boot button for 5s wile the programm is running.

## Development in the DevContainer

This project has a dev container setup. With dev container you can build and enter a container that has alle the necessary tools installed for development. To use it you need to have Docker installed and running and the [Dev Container Extension (VScode)](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers)/[Dev Container OSS Extension (VScodium)](https://open-vsx.org/vscode/item?itemName=s-h-a-d-o-w.dev-containers-oss) installed.

When opening the project afterwards an option to open the enter the devcontainer will be shown:

![Open in DevContainer](./readme_assets/Open_in_Dev_Container.png)

### Running DevContainer with Podman

Podman can be used as an alternative to docker. For this to work `Dev Container` Extension must be setup to use podman instead of docker (in the Settings). When using `Dev Container OSS` this option doesn't exist. Instead you can create a symbol link in a folder that is in `PATH` (for docker and docker-compose). Afterwards it should work.
Podman can be used as an alternative to docker. For this to work `Dev Container` Extension must be setup to use podman instead of docker (in the Settings). When using `Dev Container OSS` this option doesn't exist. Instead you can create a symbol link in a folder that is in `PATH` (for docker and docker-compose). Afterwards it should work.

### Running DevContainer with VSCode-/VSCodium-Flatpak

Because the flatpak is in a sandbox it cant access local commands and folders directly. The follow steps allow the flatpak to work with DevContainers.

#### Allow proposed Apis (only if VSCodium)

When running VSCodium as a flatpak some apis of VSCodium must be activated for the extension to work (if you're using VSCode you can skip this step):

In the Command Pallet (`ctrl` + `shift` + `P`) run this:

```
Preferences: Configure Runtime Arguments
```

Here add this settings to enable the propsed apis for the `Dev Container OSS` Extension:

```json
  "enable-proposed-api": [
		"s-h-a-d-o-w.dev-containers-oss"
	]
```

#### Install Podman compose (only if Podman)

Podman compose must be installed. If you haven't done that already you can do it in the `Docker Desktop`-App under `Extensions > Compose Extensions`. If you are on a system that has its files readonly, make sure you disable the write protection before and enable it again afterwards.

On the StreamOs it can be done with this command:

```bash
# Disable the write protection for the steamos
sudo steamos-readonly disable

# Install podman compose with Docker Desktop

# Enable the write protection for the steamos
sudo steamos-readonly enable

# Be aware that steamos resets everything that is in folders which 
# are under its write protection, when a major update is done.
# Disabling the readonly doesn't change that.
# That mean that this step likely must be repeated after an update (but only this one).
```

#### Create Symbol-Link for Podman (only if Podman)

When using Podman and the VSCode `Dev Container` Extension the path of the docker executable can be changed in the settings. When using VSCodium and `Dev Container OSS` Extension it can't be changed in the settings. Instead a symbol link must be created so that the extension can call `docker` but is redirected to `podman`. This works because both have the same API.

```bash
ln -s /usr/bin/podman /usr/bin/docker
```

When using the VSCode-/VSCodium-Flatpak this wont work, because of permissions. Instead run this command:

```bash
cat > ~/.local/bin/docker <<'EOF'
#!/bin/sh
exec flatpak-spawn --host /usr/bin/podman "$@"
EOF

chmod +x ~/.local/bin/docker

cat > ~/.local/bin/docker-compose <<'EOF'
#!/bin/sh
exec flatpak-spawn --host /usr/bin/podman compose "$@"
EOF

chmod +x ~/.local/bin/docker-compose
```

Instead of a symbol link it creates a script that routes the parameters of `docker` to podman outside the sandbox. Since this needs an extra permission an other command is necessary:

```bash
flatpak override --user --talk-name=org.freedesktop.Flatpak com.vscodium.codium
```

Now the dev container can see `podman` (through the symlink). But for flatpaks specificity one problem remains. Since podman is started on the host outside the sandbox it will try to store temp fils in /tmp. But the VSCode/VSCodium-Flatpak doesn't have access to that directory. Instead of granting access to this directory a new can can be created and then flatpak can be told to use this one:

```bash
mkdir -p /home/{USERNAME}/devcontainer-tmp

flatpak override --user --env=TMPDIR=/home/{USERNAME}/devcontainer-tmp com.vscodium.codium
```

After these steps the DevContainer should be able to build.