// Adapts the 2D representation context in write.rs and pcurve mapping in write/topology.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private ulong? _parameterContext;

    /// <summary>Adds a STEP parameter curve in the normalized UV chart of its associated surface.</summary>
    /// <param name="curve">The planar curve and its surface.</param>
    /// <returns>The PCURVE instance ID.</returns>
    /// <exception cref="ArgumentNullException">The parameter curve is null.</exception>
    /// <exception cref="ArgumentException">The planar geometry cannot be represented in two coordinates.</exception>
    /// <exception cref="NotSupportedException">The curve or associated surface has no supported STEP representation.</exception>
    public ulong AddParameterCurve(StepParameterCurve curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return AddParameterCurve(curve, 0);
    }

    /// <summary>Adds a spline parameter curve, mapping its controls to the written surface chart.</summary>
    /// <param name="surface">The support on which the UV curve is defined.</param>
    /// <param name="curve">A polynomial or homogeneous B-spline in the support's original chart.</param>
    /// <returns>The PCURVE instance ID.</returns>
    /// <exception cref="ArgumentNullException">The surface or curve is null.</exception>
    /// <exception cref="ArgumentException">The mapped geometry cannot be represented with finite coordinates.</exception>
    /// <exception cref="NotSupportedException">The surface or spline has no supported STEP representation.</exception>
    public ulong AddParameterCurve(ISurface3d surface, ICurve2d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var support = AddSurface(surface, out var map);
        var (spline, rational) = curve switch
        {
            BSplineCurve2d polynomial => (polynomial.EmbeddedCurve, false),
            HomogeneousBSplineCurve2d homogeneous => (homogeneous.EmbeddedCurve, true),
            _ => throw new NotSupportedException("Writing a parameter curve requires a polynomial or homogeneous UV spline."),
        };
        return AddMappedParameterSpline(support, spline, rational, map);
    }

    private ulong AddMappedParameterSpline(ulong support, HomogeneousBSplineCurve spline, bool rational, StepSurfaceParameterMap map)
    {
        var controls = spline.ControlPoints;
        var mapped = new Point3d[controls.Length];
        var weights = rational ? new double[controls.Length] : [];
        for (var i = 0; i < mapped.Length; i++)
        {
            var control = controls[i];
            if (control.Weight <= 0 || !control.TryGetCartesianPoint(out var uv))
                throw new NotSupportedException("A STEP parameter spline needs finite Cartesian controls and positive weights.");
            if (uv.Z != 0)
                throw new ArgumentException("A parameter spline must lie in its two-dimensional coordinate plane.", nameof(spline));
            var point = map.Map(new(uv.X, uv.Y));
            mapped[i] = new(point.X, point.Y, 0);
            if (rational)
                weights[i] = control.Weight;
        }
        return AddParameterCurve(support, AddSplineCurve(spline.Degree, mapped, spline.Knots, weights, planar: true));
    }

    private ulong AddParameterCurve(StepParameterCurve curve, int depth)
    {
        var surface = AddSurface(curve.Surface, depth, out var map);
        if (!map.UsesOriginalDirections)
            throw new NotSupportedException("The parameter curve requires a change of STEP surface coordinates.");
        var geometry = curve.EmbeddedCurve;
        if (map.Offset != default)
            geometry = TranslateParameterGeometry(geometry, Frame3d.Identity.Translate(new(map.Offset.X, map.Offset.Y, 0)), depth);
        var planar = AddCurve(geometry, depth, planar: true);
        return AddParameterCurve(surface, planar);
    }

    private static ICurve3d TranslateParameterGeometry(ICurve3d curve, Frame3d translation, int depth)
    {
        CheckGeometryDepth(depth);
        if (curve is not StepTrimmedCurve trim)
            return GeometryTransforms.TransformCurve(curve, translation);

        var basis = TranslateParameterGeometry(trim.Basis, translation, depth + 1);
        return new StepTrimmedCurve(basis, trim.Interval, [.. trim.Trim1.Select(TranslateSelection)],
            [.. trim.Trim2.Select(TranslateSelection)], trim.SenseAgreement, trim.Preference);

        StepTrimSelection TranslateSelection(StepTrimSelection selection) => selection is StepTrimSelection.Cartesian cartesian
            ? new StepTrimSelection.Cartesian(translation.ToWorld(cartesian.Point))
            : selection;
    }

    private ulong AddParameterCurve(ulong surface, ulong planar)
    {
        var context = _parameterContext ??= _writer.AddComplex(
            new StepRecord("GEOMETRIC_REPRESENTATION_CONTEXT", [new Integer(2)]),
            new("PARAMETRIC_REPRESENTATION_CONTEXT", []), new("REPRESENTATION_CONTEXT", [new Text("2D SPACE"), Unnamed]));
        var definition = _writer.AddShared("DEFINITIONAL_REPRESENTATION", Unnamed, new List([new Reference(planar)]), new Reference(context));
        return _writer.AddShared("PCURVE", Unnamed, new Reference(surface), new Reference(definition));
    }

    private ulong AddSurfaceCurve(StepSurfaceCurve curve, int depth)
    {
        var spatial = AddCurve(curve.SpatialCurve, depth + 1);
        var associated = ImmutableArray.CreateBuilder<StepParameter>(curve.Associations.Length);
        foreach (var item in curve.Associations)
            associated.Add(new Reference(item is StepParameterCurve pcurve
                ? AddParameterCurve(pcurve, depth + 1)
                : AddSurface(item.Surface, depth + 1, out _)));
        var name = curve.Kind switch
        {
            StepSurfaceCurveKind.Seam => "SEAM_CURVE",
            StepSurfaceCurveKind.Intersection => "INTERSECTION_CURVE",
            StepSurfaceCurveKind.BoundedSurface => "BOUNDED_SURFACE_CURVE",
            _ => "SURFACE_CURVE",
        };
        var preferred = curve.PreferredRepresentation switch
        {
            StepCurveRepresentation.FirstParameterCurve => "PCURVE_S1",
            StepCurveRepresentation.SecondParameterCurve => "PCURVE_S2",
            _ => "CURVE_3D",
        };
        return _writer.AddShared(name, Unnamed, new Reference(spatial), new List(associated.MoveToImmutable()), new Enumeration(preferred));
    }
}
