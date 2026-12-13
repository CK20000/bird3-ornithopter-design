# bird3 generative skeleton frame (PA12-MJF): 441 struts, 47.4 g incl. mount pads

- ground structure: 185 nodes, 1172 candidate struts (after the envelope and keep-out tests)
- LP optimum volume 29013 mm^3; struts kept 441; sized volume 41635 mm^3 + nodes
- diameters 1.4 .. 3.9 mm (minimum printable 1.4 mm); 204 struts above the minimum
- mass: struts and nodes 43.4 g + mount pads ~4 g = **47.4 g**
- worst stress utilisation 0.99, worst buckling utilisation 0.99 (safety factors included in the allowables)
- battery tray sag 0.047 mm per g, tail sag 0.199 mm per g
- first natural frequencies with the component masses (mechanism fixed): 31, 52, 56, 61, 66 Hz (flapping 7-12 Hz)

| load case | class | allowable [MPa] | max deflection [mm] |
|---|---|---:|---:|
| flight +4 g, tail download 3 N | flight | 12 | 0.85 |
| lateral 3 g, tail side force 1.5 N | flight | 12 | 1.04 |
| longitudinal 4 g | rare | 24 | 0.28 |
| belly landing 10 g on the battery | rare | 24 | 5.62 |
| one wing blocked: 1.44 N m at the bar anchor | abnormal | 32 | 5.51 |
| tail roll moment 0.12 N m | flight | 12 | 0.45 |
