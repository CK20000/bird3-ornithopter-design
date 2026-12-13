# bird3 generative wireframe frame (PA12-MJF): 437 struts, 27.9 g incl. mount pads

- ground structure: 154 nodes, 643 candidate struts (after the envelope and keep-out tests)
- LP optimum volume 8395 mm^3; struts kept 437; sized volume 23080 mm^3 + nodes
- diameters 1.4 .. 2.7 mm (minimum printable 1.4 mm); 164 struts above the minimum
- mass: struts and nodes 23.9 g + mount pads ~4 g = **27.9 g**
- worst stress utilisation 0.97, worst buckling utilisation 0.98 (safety factors included in the allowables)
- battery tray sag 0.006 mm per g, tail sag 0.280 mm per g
- handling: softest surface node 2.27 mm per N, median 0.26 mm per N
- first natural frequencies with the component masses (mechanism fixed): 37, 53, 55, 81, 84 Hz (flapping 7-12 Hz)

| load case | class | allowable [MPa] | max deflection [mm] |
|---|---|---:|---:|
| flight +4 g, tail download 3 N | flight | 12 | 1.24 |
| lateral 3 g, tail side force 1.5 N | flight | 12 | 0.75 |
| longitudinal 4 g | rare | 24 | 0.20 |
| belly landing 10 g on the battery | rare | 24 | 2.09 |
| one wing blocked: 1.44 N m at the bar anchor | abnormal | 32 | 2.56 |
| tail roll moment 0.12 N m | flight | 12 | 0.27 |
| poke 1 N at any surface node in any direction (handling) | rare | 24 | 2.95 |
