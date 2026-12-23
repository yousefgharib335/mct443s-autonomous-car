# Car CAD (Autodesk Inventor)

| File | Contents |
| --- | --- |
| `Assembly1.iam` | Car assembly. |
| `cad for ros.iam` | Assembly the Gazebo car model in `src/mct443s_description` was exported from. |
| `webcam_beyind.STEP` | Webcam model as STEP. |

The other files are the parts. Keep the folders as they are, because the
assemblies find their parts by these paths. To open the car, make this folder
the workspace of an Inventor project, then open one of the assemblies.

Each part has a material and a color. The chassis, battery holder, wheels and
ultrasonic holder match the real car, and the other materials are assumed.
Inventor uses one material per part, so the weights it shows are estimates.
