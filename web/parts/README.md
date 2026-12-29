# The parts view

`../parts.html` is the page behind the **See parts** button. It also opens by itself, without the internet: double-click it. One button pulls every part of the arm straight out while the arm stands still, and names the important ones. Press it again to put the arm back together.

These are the files it is built from:

- `names.js`: the part names. The list of important parts is `MAIN`.
- `main.js`: the page. `style.css`: its look.
- `export_parts.py`: copies the parts out of `cad/scara_robot.blend` and `cad/robot_arm.blend` into `scara.js` and `robot.js`. Those two files are large and only needed to rebuild, so they are not kept here.

To rebuild after changing something, run in this folder:

    Blender -b --factory-startup --disable-autoexec ../../cad/scara_robot.blend --python export_parts.py -- scara.js theta1_deg=0 theta2_deg=0 explode=0 covers=1
    Blender -b --factory-startup --disable-autoexec ../../cad/robot_arm.blend --python export_parts.py -- robot.js explode=0 covers=1
    node <teardown skill folder>/sims/build.mjs .

Then copy the page it makes to `../parts.html`.

Made with [teardown](https://github.com/elvarofficial/teardown), MIT licence, see `TEARDOWN_LICENSE.txt`.
