# Edit Map
[日本語](map_edit_ja.md)

> [!CAUTION]
> **Prerequisites**
> - You have completed the steps in [**Create a map**](/docs/map_slam.md) in advance.

## Open the Editor and Load a Map
1. Connect an external PC such as Katana PC to the G1, and SSH into the G1 with **display forwarding enabled**:
    ```bash
    ssh -X unitree@192.168.123.164
    ```

1. Navigate to `g1_ws` on the G1:
    ```bash
    cd g1_ws
    ```

1. Launch the map editor using the following command:
    ```bash
    python3 src/mapeditor.py
    ```
    The launch is successful if the editor shown below opens. If you encounter the following error, display forwarding is not configured properly; please check your `ssh` command:
    ```
    _tkinter.TclError: no display name and no $DISPLAY environment variable
    ```
    <br><img width=80% src="https://i.imgur.com/qqrrifC.png"/>

1. Click the "Load" button to load a map.<br>
    <img width=80% src="https://i.imgur.com/JMWQ77I.png"/>

1. Select the `map` directory from the "Directory" menu.<br>
    <img width=80% src="https://i.imgur.com/qLee6hP.png"/>

1. Select the map data you wish to open. Data in `yaml`, `png`, and `pgm` formats are supported.<br>
    <img width=80% src="https://i.imgur.com/n88IATp.png"/>

1. After selecting the map data to open, click "Open".<br>
    <img width=80% src="https://i.imgur.com/vpc4Rd6.png"/>

1. The map data is loaded into the editor. Click "OK" to return to the editor view.<br>
    <img width=80% src="https://i.imgur.com/WHxNvNJ.png"/>

1. Editor overview:<br>
    - `Files`<br>
        Load files and save modifications
    - `Edit`<br>
        Undo edits and step back operations
    - `Color`<br>
        Select the color to use on the map
    - `Tool`<br>
        Select pencil tool type
    - `View / Size`<br>
        Adjust pencil size and preview size
    <img width=80% src="https://i.imgur.com/5UAzArx.png"/>


## How to Edit
The following example explains how to draw obstacle lines:

1. Select "Wall" (obstacle area) from the "Color" property.<br>
1. Select "Line" (straight line tool) from the "Tools" property.<br>
1. Click the starting point. A blue line preview will be displayed on the canvas.<br>
1. Click the end point.<br>
    <img width=80% src="https://i.imgur.com/qTByshn.png"/>

1. An obstacle area will be drawn as a straight line.<br>
    <img width=80% src="https://i.imgur.com/vyz6dgi.png"/>

## How to Save
1. Click the "Save" button.<br>
    <img width=80% src="https://i.imgur.com/Mnvid6n.png"/>

1. When the dialog appears, click "Save". Do not change the filename at this step.<br>
    <img width=80% src="https://i.imgur.com/JSsAyw8.png"/>

1. When the overwrite confirmation prompt appears, click "Yes".<br>
    <img width=80% src="https://i.imgur.com/vfldZyz.png"/>

1. The operation is complete when the save success dialog is displayed.<br>
    <img width=80% src="https://i.imgur.com/mAJGnc7.png"/>

1. Close the window to finish.<br>
    <img width=80% src="https://i.imgur.com/idLjTmr.png"/>

---

- [🏡 Back to README](/README.md)
