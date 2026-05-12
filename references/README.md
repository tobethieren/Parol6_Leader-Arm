# References and acknowledgements

This folder contains supporting reference material used by the project.

## One Euro Filter reference

Included paper:

- `CHI2012-casiez.pdf`

Bibliographic reference:

> Géry Casiez, Nicolas Roussel, and Daniel Vogel. *1€ Filter: A Simple Speed-based Low-pass Filter for Noisy Input in Interactive Systems.* Proceedings of CHI 2012, pp. 2527-2530.

## Why this filter is relevant here

The leader arm is read through potentiometers on an embedded controller. That creates a typical teleoperation signal-processing problem:

- small sensor noise and ADC jitter are visible when the operator is nearly still,
- overly aggressive smoothing adds lag,
- lag is very noticeable during faster guidance movements.

The One Euro Filter is relevant because it adapts its cutoff frequency to the apparent motion speed:

- **slow motion / near standstill** -> stronger smoothing -> less visible jitter,
- **fast motion** -> lighter smoothing -> less perceived delay.

That makes it a good fit for a leader-follower robot where both stability and responsiveness matter.

## How the paper connects to this implementation

In `src/main.cpp`, each axis has:

- a minimum cutoff,
- a beta term,
- a derivative cutoff.

This matches the practical tuning logic of the One Euro approach:

- `mincutoff` defines the base stability near standstill,
- `beta` controls how aggressively the filter opens during faster motion,
- `dcutoff` smooths the derivative estimate used for adaptation.

The implementation is intentionally lightweight so it remains suitable for an Arduino Mega while still improving teleoperation quality.

## Project acknowledgements

This project was developed at KU Leuven.

This work was completed as part of an assignment for the course **Intelligent Machines**, taught by **Prof. Dr. Ir. Dino Accoto**, with supervision and guidance from **Dimitri Coppens**.

The mechanical part of this project was carried out entirely by **Oscar Cleays**.

The software and firmware implementation for this repository was developed by **Tobe Thieren**.

We would like to thank **Koert Bruggeman** for access to the robots used in the lab environment.

The project also started from code and ideas connected to the **PAROL6** robot platform. The current firmware has evolved from that starting point, but this origin should remain acknowledged clearly in the repository.
