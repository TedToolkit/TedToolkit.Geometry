# Surface and volume directional derivatives

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_DirectionalDerivs` | `ParametricDirectionalDerivatives.TryEvaluateSurface` |
| `smgu_VolDirectionalDerivs` | `ParametricDirectionalDerivatives.TryEvaluateVolume` |
| `smgu_2ndDirectionalDerivs` | `ParametricDirectionalDerivatives.TryReparameterizeSurfaceSecondOrder` |

## One direction

The caller supplies a position at index zero and the partial derivatives
in a rectangular UV table or cubic UVW table. V varies fastest for a
surface and W varies fastest for a volume. The table dimensions set the
stride even when some higher-order entries are unused.

The surface computes through the smaller available order in U and V.
The volume computes through its available order. Both cap the result at
order three. The result contains a typed position, and unavailable
derivatives are null. Entries outside the contracted total order are
ignored. A successful position-only result requires only a finite position
and the stated storage dimensions.

When derivatives are available, the solver normalizes the supplied
direction in parameter space. The first derivative contracts the
Jacobian, the second contracts the symmetric Hessian, and the third
contracts the third partials with their multinomial coefficients. In
three dimensions the UVW mixed partial has coefficient `6 * u * v * w`.

The pinned routines continue after failed normalization. The surface
uses the original tiny or zero direction and the volume substitutes
the W axis. Squared lengths can also overflow for large finite
directions, producing zero derivatives. The managed solver rejects a zero
direction when derivatives are requested and normalizes tiny and large
nonzero inputs by their largest component before computing their length.

## Two directions

The two directions are the columns of an affine parameter map into
the old UV coordinates. Their magnitudes are retained, and zero or
linearly dependent columns are allowed. The caller supplies the
position, the first partials, and the three second partials in a 3 by 3
table. The named output contains both first derivatives and the three
independent entries of the new Hessian.

The mixed entry contracts the old Hessian with one copy of each
direction. The managed computation combines the direction and partial
exponents separately to avoid premature underflow or overflow in their
products. All three routines return false for an incomplete table or
a non-finite consumed result.

## Differential verification

The probes compare positions, every returned derivative, and the unused
zero entries of the native mixed result. Numeric comparisons use an
absolute tolerance of `1e-12` plus `1e-11` times the reference magnitude.
The tiny native surface derivative is rescaled for comparison. Independent
centered stencils recover the derivatives of a cubic polynomial restricted
to a line or a pair of parameter directions. The cases cover unequal
strides, derivative order limits, direction reversals, singular affine
maps, and extreme products. The pinned test corpus has no dedicated
executable entry for these three routines.
