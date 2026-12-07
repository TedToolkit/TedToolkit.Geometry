// Adapts placed revolutions in SolidCore's solidcore-step/src/write/topology.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private ulong AddPlacedRevolution(PlacedRevolutionSurface3d surface, int depth, out StepSurfaceParameterMap parameterMap)
    {
        var placement = surface.Placement;
        var k = surface.UnitAxis;
        var profile = surface.Profile;
        var axisOrigin = surface.AxisOrigin;
        var turn = 1d;
        if (placement != Transform3d.Identity)
        {
            // A placement must map the perpendicular plane by one scale and the axis by another.
            var perpendicular = k.Cross(Math.Abs(k.X) < 0.9 ? new(1, 0, 0) : new(0, 1, 0));
            perpendicular.TryNormalizeDirection(out var radial);
            var first = placement.Transform(radial);
            var second = placement.Transform(k.Cross(radial));
            var axial = placement.Transform(k);
            var across = first.Length;
            var along = axial.Length;
            const double tolerance = 1e-9;
            if (!double.IsFinite(across) || !double.IsFinite(along) ||
                !first.TryNormalizeDirection(out var x) || !second.TryNormalizeDirection(out var y) ||
                !axial.TryNormalizeDirection(out k) ||
                Math.Abs(second.Length - across) > tolerance * across ||
                Math.Abs(x.Dot(y)) > tolerance || Math.Abs(x.Dot(k)) > tolerance || Math.Abs(y.Dot(k)) > tolerance)
                throw new NotSupportedException("The placement does not preserve surfaces of revolution.");

            turn = x.Cross(y).Dot(k) < 0 ? -1 : 1;
            axisOrigin = placement.Transform(axisOrigin);
            var uniform = Math.Abs(across - along) <= tolerance * Math.Max(across, along);
            profile = PlaceRevolutionProfile(profile, placement, uniform ? across : null);
        }

        parameterMap = surface.ProfileParameterFirst ? new(new(0, 1), new(turn, 0)) : new(new(turn, 0), new(0, 1));
        if (profile is Ellipse3d ellipse && ellipse.XRadius < ellipse.YRadius)
        {
            var original = ellipse.Frame;
            if (!Frame3d.TryCreate(original.Origin, original.YAxis, original.XAxis.Scale(-1), out var rotated))
                throw new ArgumentException("The ellipse profile cannot define a finite STEP frame.", nameof(surface));
            // Put the major axis first and carry the phase change into the written profile coordinate.
            profile = new Ellipse3d(rotated, ellipse.YRadius, ellipse.XRadius);
            parameterMap = parameterMap with { Offset = new(0, -Math.PI / 2) };
        }
        return AddRevolution(profile, new(axisOrigin, k), depth);
    }

    private static ICurve3d PlaceRevolutionProfile(ICurve3d profile, Transform3d placement, double? uniformScale) => profile switch
    {
        Line3d or LineSegment3d or Polyline3d or BSplineCurve or HomogeneousBSplineCurve => Brep.MapCurve(profile, placement),
        Circle3d circle when uniformScale is double scale =>
            new Circle3d(PlaceProfileFrame(circle.Frame, placement), circle.Radius * scale),
        Ellipse3d ellipse when uniformScale is double scale =>
            new Ellipse3d(PlaceProfileFrame(ellipse.Frame, placement), ellipse.XRadius * scale, ellipse.YRadius * scale),
        _ => throw new NotSupportedException("The profile cannot keep its STEP curve form under the revolution placement."),
    };

    private static Frame3d PlaceProfileFrame(Frame3d frame, Transform3d placement) =>
        Frame3d.TryCreate(placement.Transform(frame.Origin), placement.Transform(frame.XAxis), placement.Transform(frame.YAxis), out var mapped)
            ? mapped : throw new ArgumentException("The placed profile cannot define a finite STEP frame.", nameof(placement));
}
