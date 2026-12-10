# Warehouse Robotics Without a Lab

## Inspiration and audience

How does a student learn when a robot should brake if their classroom has no mobile robot? This project gives students a warehouse where they can change one physical condition, predict an outcome and check their prediction against measurements.

## What a student can do

Start the four-aisle patrol. A compact tracked robot follows four 10 m aisles and raises and lowers its torso at each midpoint. A 1 kg box on a 2.5 m shelf reaches 2.80 m above the floor. Move the same box 5 cm over the shelf edge and it still exerts about 9.81 N of downward load. The signed edge margin reveals the overhang.

Run the falling-box preset and the center of mass starts beyond the edge. Gravity tips the box into the aisle. Two rows of forward range sensors trigger braking at about 43 cm. In this run the robot settles with about 31 cm of measured clearance. The offline replay lets a student find the last shelf contact, the first floor contact and the moment the wheels start to slow. A class can compare two runs using just the exported HTML files.

Two other exercises use a compact mobile base with a Unitree G1 upper body. The robot transfers a 250 g box into a bread tray, and uses both hands to lift a sphere and carry it one metre. The videos show when virtual springs assist the grasp.

For a dispatch exercise, students enter a product, quantity and shelf address, then run a dated order with two robots. Each robot reads the shelf address, then scans a second ArUco marker on the carton with a camera beside its suction cup. Students can swap two cartons and watch one robot flag the misplaced carton and switch products while its partner finishes its assigned pick. The order can use matching stock from another slot. If stock runs short, the ledger keeps the loaded cartons and the quantities still needed. The two robots reach opposite faces of the same rack from neighboring aisles. R1 brings an empty four-wheel roll cage with three tall wire sides and two hinged front doors to the loading station. Both robots take turns at the crossing and load the parked cart. The doors open at the loading station. Once the robots have loaded the order and cleared the opening, both doors close and latch before R1 tows the cage to outbound. A partly loaded cart moves to a holding bay so the next order can use the loading station. SQLite tracks the quantity still needed for each product. Batch dispatch processes new orders first, then returns waiting carts for available items. The four-box order uses three shelf heights within a 2.5 m rack. A separate mast raises the camera and suction pad to the requested tier. After picking, the robot clears the shelf and lowers the load for transport. The inventory history shows which robot picked each box, where it came from and what remains for the next order. [Picking around a misplaced carton](media/item-mismatch.mp4) | [Two-robot dispatch video](media/fleet-picking.mp4) · [Inventory after dispatch](media/sector-stock.html)

## How it works

Python builds the warehouse in MuJoCo and runs the controllers. The patrol uses measured position, heading, lift displacement and forward range to decide when to drive, lift, brake or end a run. The rack inspection uses simulated contact forces and the rotated footprint of the box to distinguish support from overhang. A JavaScript viewer draws the route and the lift measurements from the saved telemetry.

## A challenge and a limitation

A shelf post and its top panel can support the same box at the same height. Counting only the panel understated the load. The inspection now sums the upward support at the top surface across both parts. Three forward rays missed a 10 cm tall box and a 4 cm wide box in two trials. Adding a lower row of 13 rays let the robot stop about 31 cm short in both trials. A 1 cm obstacle still fit between those rays. The patrol now also uses the simulated positions and dimensions of floor cargo to check the braking path and turning radius. Tests cover stopping before contact in both cases.

The demonstrations and measurements come from simulation. A classroom trial could test whether students can use the traces to explain why two similar-looking runs finish differently.

[Demonstration video](media/build4all-demo.mp4) · [Falling-box replay](media/patrol-stop.html) · [Model provenance and setup](../README.md)
