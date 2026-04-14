# Integrity

![Preview](./preview.png)

Integrity is a simple C++ physics engine built around Velocity / Störmer-Verlet style motion updates.

It was made as a small personal project to simulate the Artemis II mission and to commemorate the splashdown of Artemis II. The goal was not to build a perfect aerospace-grade simulator, but to make something clean, understandable, and visual: a lightweight physics sandbox that could model major bodies, apply forces, and show the mission in motion.

At its core, the project simulates bodies in 3D space with position, velocity, mass, and force, then advances them forward through time using a simple Verlet-based integration approach. On top of that, it includes a rough Artemis II mission model with Earth, the Moon, and the vehicle, along with a basic Raylib viewer so the simulation can be seen rather than just printed out.

This project exists as both a technical experiment and a tribute piece: a way to mark Artemis II with something interactive, compact, and built from first principles.

Trajectory checkpoint data used by the current Artemis II propagation is credited to the NASA JPL Horizons system.

Horizons query parameters used for this dataset:

- Target Body: Artemis II (spacecraft) (`Integrity=2026-069A`)
- Coordinate Center: Geocentric (`code: 500`)
- Time Specification: Start=`2026-04-02 01:58:32.305 TDB`, Stop=`2026-04-10 23:54:22.857 TDB`, Step=`1 hour`
- Table Settings: defaults
