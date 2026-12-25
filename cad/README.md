# Car CAD (Autodesk Inventor)

This is the car with one ball caster at the front.

![The caster car from the front, the inside, and from below](caster%20car.png)

| File | Contents |
| --- | --- |
| `caster car.iam` | Car assembly with the electronics. |
| `caster cad for ros.iam` | Assembly the Gazebo car model in `src/mct443s_description` was made from. |
| `bull_eye_wheel.ipt` | Ball caster, one part. |
| `Content Center Files/` | Bolts and nuts of the caster, from Inventor's Content Center. |
| `webcam_beyind.STEP` | Webcam model as STEP. |

The other files are the parts. Keep the folders as they are, because the
assemblies find their parts by these paths. To open the car, make this folder
the workspace of an Inventor project, then open one of the assemblies. If
Inventor asks for a bolt or nut, pick it from `Content Center Files/`.

The ball is drawn 6.1 mm above the bottom of the wheels, so the car rests
2.4 degrees nose down. Lowering the caster 6.1 mm on its bolts would level it.

Each part has a material and a color. The chassis, battery holder, wheels and
ultrasonic holder match the real car, and the other materials are assumed.
Inventor uses one material per part, so the weights it shows are estimates.
