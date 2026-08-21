## LBR iiwa 7 autonomously handles wire loop parcours by using controllers, and some hardcoded logic, and some simulation.

### Static IP Setting

Set up a __static ip__ on the network interface connected to the robot. The settings are:
- Subnetmask: `255.255.255.0`
- Robot IP: `172.31.1.147`
- Your IP: `172.31.1.x`, where `x` is __not__ `147`
