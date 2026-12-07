# periodic parameter interval

| Native geometry operation | Managed API |
| --- | --- |
| Period and bounded constructors, `GetPeriod`, `GetMin`, `GetMax` | `Full`, endpoint constructor, `Period`, `Start`, `End` |
| `SetMinMax`, `SetEmpty`, `SetFullPeriod` | `TryWithBounds`, `Clear`, `WithFullPeriodFlag`. `Empty` creates an empty value on a known period. |
| `IsInit`, `IsEmpty`, `IsPoint`, `IsIvl`, `GetFullPeriod`, `IsFullPeriod`, `CrossesSeam`, `AssertValid` | `IsInitialized`, `IsEmpty`, `IsPoint`, `IsRegion`, `IsFullPeriod`, `CrossesSeam`, `IsValid` |
| `ContainsValue`, `IsValueOnBoundary`, `IsContainedBy`, `AreDisjoint`, native equality | `Contains`, `IsOnBoundary`, `IsContainedBy`, `IsDisjointFrom`, `IsApproximatelyEqualTo` |
| `GetMid`, `GetLength`, `GetTLeftEval`, `MapValue`, `NormalizeValue`, `Evaluate` | `Midpoint`, `Length`, `IsOnStartSide`, `NormalizeValue`, `Evaluate` |
| `Invert`, `Compliment`, `ExpandAbsolute`, `Translate` | `Reverse`, `Complement`, `Expand`, `Translate` |
| `AddValue`, `AddInterval`, `Union`, `Intersect`, `Subtract` | `Include`, `TryIncludeInterval`, `TryUnion`, `TryIntersect`, `TrySubtract` |

For example, `new PeriodicParameterInterval(8, 2, 10)` crosses the seam in the
direction from 8 through 10 and 0 to 2. Its length is 4 and both normalized
evaluation at 0.5 and the midpoint give 0. The implementation uses SMLib's
scaled zero, `1e-12 * (1 + abs(period))`, with each operation's native
inequality. `IsOnBoundary` treats both seam encodings as equivalent.
`Contains` applies the native membership rule, which excludes the exact
start of this wrapping interval. `NormalizeValue` shifts by one period at
most, so large translations can leave a bound outside the primary domain.

The port retains the native empty endpoint encoding, the independent full-period
flag and the special-case set operation statuses. For example, disjoint subtraction
returns false with the original interval as its first piece. Intersection can
report `Region` for a contained point because the native containment branch passes
through that operand. An input whose endpoints coincide creates a point through
the constructor. Bound replacement interprets coincident endpoints as full by
default, with an explicit option to keep a point.

The managed constructor requires a finite positive period and primary-period
endpoints. Failed bound replacement retains the current value, and binary
operations check period agreement. The C# default is an uninitialized empty
value with period zero. The native public constructors always set a period, and
the inline `IsInit` implementation compares a Boolean flag with a floating-point
sentinel. Ordinary C# record equality compares the stored value. Approximate
equality is exposed as a named method. C# value lifetime, formatting, and type
identity cover native copying, destruction, `Dump`, and RTTI. `IsValid`
exposes the validity predicate without the native assert-report transport.

It precedes a macro and unrelated test helpers. The periodic interval
contributes zero TUnit cases to keep the upstream-to-managed test count
aligned.
