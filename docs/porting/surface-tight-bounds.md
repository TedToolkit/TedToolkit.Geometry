# Tight surface bounds

```csharp
Bounds3d box = surface.GetTightBounds(new Bounds2d(0.2, 0.1, 0.8, 0.9),
    tolerance: 1e-8);
```

The tolerance controls the excess allowed per face in model units,
subject to floating-point roundoff. Zero uses the numerical
precision of the normalized support calculation. A point-sized
rectangle evaluates the requested pair directly. A bilinear patch
uses its four clipped corner positions, which are the Cartesian
controls of the corresponding rational or polynomial subpatch.

For higher-degree or multi-span surfaces the search computes
enclosures for both signs of the three world axes. Clipped rational
Bézier control values bound each scalar coordinate. Stationary
boundary samples supply candidate supports. When a control enclosure
still exceeds the requested tolerance, the solver can verify a
sharper bound by checking the Bernstein polynomial `Q - bound * W`
over the cell. A Hessian bound gives a Taylor upper estimate around
a known sample. This can enclose a diagonal ridge without computing
the individual parameters of its continuous maximum. Cells that
need further resolution are subdivided.
