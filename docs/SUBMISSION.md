# Warehouse Robotics Without a Lab

The shelf address is right. Should the robot pick? In a classroom without a warehouse robot, a student can test that decision by changing an order or covering an item label. The 84-second video follows a four-item order for destination B and shows a separate wrong-item trial. The English and Korean lesson opens in a browser and lets students check their predictions against the two robots’ camera readings. [Watch the demo](https://mymh121-spec.github.io/build4all_andrew/) · [Open the dispatch lesson](https://mymh121-spec.github.io/build4all_andrew/dispatch-lab.html?lang=en)

## What students investigate

1. **Read before picking.** A robot checks the aisle, rack face and tier, scans the item and lifts it to the cart. In the lesson, R1 expects PARTS. Cover the label and it holds the slot for inspection. Swap the box with a roll tray and it records the unexpected SKU. In both runs R2 verifies SUPPLIES and loads it. The cart moves to holding with one item still due.
2. **Recover the order.** Choose what the operator should do next. After the operator restores the items and releases the hold, the controller brings the same cart back, picks the missing box and dispatches two distinct units. Running the order again creates no further shipments.
3. **Compare assignments.** Start from two copies of the same stock, batteries and order. With PARTS in aisle 4 and SUPPLIES in aisle 1, queue order finished in 265.62 simulation seconds and nearest-eligible picking in 260.66. Both delivered two units with zero robot-to-robot contacts. The comparison shows each robot’s wait and shelf assignment so students can explain the difference.

## What we built

We built the four-aisle warehouse, tracked carriers, lifting mast, grippers, roll cages, traffic controller and dispatch lessons. MuJoCo runs the physics. OpenCV decodes shelf and item ArUco markers and destination QR codes from simulated cameras. SQLite records stock by shelf slot and unit, confirmed loads, refused loads, charging state and unfinished orders. The offline HTML displays camera events and shipment receipts captured from the same controller used by the command-line exercises. Learners can also make a box SKU from photos and measured dimensions, enter an order and run their own experiment locally. [Code and setup](https://github.com/mymh121-spec/build4all_andrew) · [Fleet exercise instructions](https://github.com/mymh121-spec/build4all_andrew/blob/main/docs/FLEET.md)

## A challenge we could reproduce

A single close-up could miss an item label when a tray replaced a box. We added a second camera view and bounded the retry count. An unreadable label now leaves the slot available for human inspection while another robot continues its own order line. The lesson distinguishes this case from a camera that successfully reads the wrong SKU. A separate cart check compares the exact cart ID at loading time, including the number when an order spans multiple carts.

## External resources and AI assistance

The separate upper-body transfer and sphere-carry exercises use the Unitree G1 model from Google DeepMind’s MuJoCo Menagerie at revision `526cc497b73413ecd990200b926be9357c6e6b26`. The warehouse and dispatch controllers are project code. OpenAI Codex assisted with implementation, test cases, debugging, documentation and preparing the demo. Measurements and camera traces come from running the simulator. [Original model](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/unitree_g1) · [Model license](https://github.com/google-deepmind/mujoco_menagerie/blob/526cc497b73413ecd990200b926be9357c6e6b26/unitree_g1/LICENSE)

## Verification and next step

The tests exercise camera reads, partial fulfillment, recovery, cart identity and shipment counts in simulation. A classroom trial would measure whether students can explain an unfamiliar failure using the recorded evidence. The project has yet to measure learning outcomes in a classroom or validate the controllers on warehouse hardware.
