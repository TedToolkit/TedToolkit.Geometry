namespace TedToolkit.Geometry.Sketch;

public sealed partial class SketchPatternGeometry2d
{
    /// <summary>Rebinds authored constraints from an earlier expansion of this pattern to the current addresses.</summary>
    /// <param name="previous">The snapshot whose addresses the authored constraints use.</param>
    /// <param name="authored">The earlier authored constraints and optional order before generated pattern rows were added.</param>
    /// <param name="cancellationToken">The token to observe during address mapping.</param>
    /// <returns>A request containing the current geometry and retained authored constraints. Pass it to <see cref="CreateRequest"/> to add the current pattern rows.</returns>
    /// <remarks>Base geometry must keep its address order and counts. Constraints touching a retired copy are omitted.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="previous"/> is null.</exception>
    /// <exception cref="ArgumentException">The snapshots use different associations or base geometry counts.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An authored operand or constraint order is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public SketchSolveRequest2d RemapConstraintsFrom(SketchPatternGeometry2d previous, SketchSolveRequest2d authored,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(previous);
        if (!ReferenceEquals(_association, previous._association) || _base != previous._base)
            throw new ArgumentException("The snapshots must expand the same association over base geometry in the same address order.", nameof(previous));

        var pointMap = SketchConstraintAddressMap2d.InitializeMap(previous.Points.Length, _base.Points);
        var segmentMap = SketchConstraintAddressMap2d.InitializeMap(previous.Segments.Length, _base.Segments);
        var circleMap = SketchConstraintAddressMap2d.InitializeMap(previous.Circles.Length, _base.Circles);
        var arcMap = SketchConstraintAddressMap2d.InitializeMap(previous.Arcs.Length, _base.Arcs);
        var conicMap = SketchConstraintAddressMap2d.InitializeMap(previous.Conics.Length, _base.Conics);
        var ellipseMap = SketchConstraintAddressMap2d.InitializeMap(previous.Ellipses.Length, _base.Ellipses);
        var controlMap = SketchConstraintAddressMap2d.InitializeMap(previous.ControlSplines.Length, _base.ControlSplines);
        var fitMap = SketchConstraintAddressMap2d.InitializeMap(previous.FitSplines.Length, _base.FitSplines);
        var active = Instances.ToDictionary(instance => instance.Id);
        foreach (var old in previous.Instances)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!active.TryGetValue(old.Id, out var updated))
                continue;
            var points = updated.Points.ToDictionary(point => point.Seed, point => point.Copy);
            foreach (var (seed, copy) in old.Points)
                if (points.TryGetValue(seed, out var mapped))
                    pointMap[copy] = mapped;

            var curves = updated.Curves.ToDictionary(curve => curve.Seed, curve => curve.Copy.Index);
            foreach (var (seed, copy) in old.Curves)
                if (curves.TryGetValue(seed, out var mapped))
                    CurveMap(copy.Kind)[copy.Index] = mapped;
        }

        var freeform = new SketchConstraintAddressMap2d.FreeformMaps(
            CopyMap(conicMap, Conics.Length, _base.Conics), CopyMap(ellipseMap, Ellipses.Length, _base.Ellipses),
            CopyMap(controlMap, ControlSplines.Length, _base.ControlSplines), CopyMap(fitMap, FitSplines.Length, _base.FitSplines));
        return SketchConstraintAddressMap2d.Remap(authored, new(Points.AsSpan())
        {
            Segments = Segments.AsSpan(), Circles = Circles.AsSpan(), Arcs = Arcs.AsSpan(),
            Conics = freeform.Conics is null ? previous.Conics.AsSpan() : Conics.AsSpan(),
            Ellipses = freeform.Ellipses is null ? previous.Ellipses.AsSpan() : Ellipses.AsSpan(),
            ControlSplines = freeform.ControlSplines is null ? previous.ControlSplines.AsSpan() : ControlSplines.AsSpan(),
            FitSplines = freeform.FitSplines is null ? previous.FitSplines.AsSpan() : FitSplines.AsSpan(),
        }, pointMap, segmentMap, circleMap, arcMap, cancellationToken, out _, freeform);

        static int[]? CopyMap(int[] map, int count, int baseCount) =>
            map.Length == baseCount && count == baseCount ? null : map;

        int[] CurveMap(SketchCurveKind2d kind) => kind switch
        {
            SketchCurveKind2d.Segment => segmentMap,
            SketchCurveKind2d.Circle => circleMap,
            SketchCurveKind2d.Arc => arcMap,
            SketchCurveKind2d.Conic => conicMap,
            SketchCurveKind2d.Ellipse => ellipseMap,
            SketchCurveKind2d.ControlSpline => controlMap,
            SketchCurveKind2d.FitSpline => fitMap,
            _ => throw new ArgumentOutOfRangeException(nameof(authored), "A constraint uses an unknown curve collection."),
        };
    }
}
