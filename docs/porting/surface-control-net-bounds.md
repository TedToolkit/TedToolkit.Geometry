# Spline-surface control-net bounds

Both queries default to zero padding. Pass `1e-5` to reproduce the native
standalone zone expansion. Padding applies after orientation selection and
adds the supplied amount to each bounded endpoint in the enclosing basis.
The library's bounds types preserve SMLib's reserved infinite endpoint
encodings. For a skew basis, padding is measured in its coordinates.

```csharp
Bounds3d world = surface.GetControlNetBounds();
PseudoBox3d oriented = surface.GetControlNetOrientedBounds(orientationHint, padding: 1e-5);
```
