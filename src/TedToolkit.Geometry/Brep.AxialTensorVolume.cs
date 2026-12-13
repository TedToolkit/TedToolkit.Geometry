using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryEncloseAxialTensorVolume(out BrepVolumeEnclosure enclosure, CancellationToken cancellationToken)
    {
        enclosure = default;
        var cap = Array.FindIndex(_faces, face => face is { Plane: not null, Loops.Length: 2 });
        if (cap < 0 || _faces.Where((_, index) => index != cap).Any(face => face is not
                { Plane: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, Loops.Length: 1,
                    Surface: { DegreeU: 3, DegreeV: 2, ControlPointCountV: 9 } }) ||
            !TryReadProjectionBounds(out var bounds, out var signs))
            return false;

        var plane = _faces[cap].Plane!;
        var axis = plane.AxisU.X == 0 && plane.AxisV.X == 0 ? 0 :
            plane.AxisU.Y == 0 && plane.AxisV.Y == 0 ? 1 :
            plane.AxisU.Z == 0 && plane.AxisV.Z == 0 ? 2 : -1;
        if (axis < 0)
            return false;

        var origin = bounds.Midpoint;
        Interval flux = default;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == cap)
                continue;
            var face = _faces[i];
            if (!CoversAxialTensorRectangle(face) ||
                !face.Surface.TryIntegrateRepeatedWeightRadialFlux(axis, origin, out var value, cancellationToken))
                return false;
            flux = flux.TightAdd(value.TightMultiply(signs[i]));
        }

        // The axial cap has zero radial flux. The field on the side charts is the mean of the
        // two transverse cardinal fields. Reuse the same fields' seam and rim closure bounds.
        var zeroHeights = new Interval[_faces.Length];
        if (!TryEncloseProjectedBoundary(VolumeProjection.Cardinal(origin, (axis + 1) % 3), zeroHeights, signs, 0,
                out var first, out _, cancellationToken) ||
            !TryEncloseProjectedBoundary(VolumeProjection.Cardinal(origin, (axis + 2) % 3), zeroHeights, signs, 0,
                out var second, out _, cancellationToken))
            return false;
        var allowance = ((Interval)first.GapAllowance).TightAdd(second.GapAllowance).TightMultiply(.5).High;
        var closed = flux.TightAdd(new(-allowance, allowance));
        if (!closed.IsFinite)
            return false;
        enclosure = new(closed.Low, closed.High, allowance);
        return true;
    }

    private bool CoversAxialTensorRectangle(BrepFace face)
    {
        var loop = GetLoop(face.Loops[0]);
        if (loop is not { Vertex: null, TrimCount: 4 })
            return false;
        var bounds = face.Surface.ActiveSurfaceBounds;
        Point3d[] corners = [new(bounds.U.Min, bounds.V.Min, 0), new(bounds.U.Max, bounds.V.Min, 0),
            new(bounds.U.Max, bounds.V.Max, 0), new(bounds.U.Min, bounds.V.Max, 0)];
        var rotation = -1;
        for (var i = 0; i < 4; i++)
        {
            var trim = loop.GetTrim(i);
            var curve = trim.ParameterCurve;
            if (curve is not (LineSegment3d or BSplineCurve or BSplineCurve2d) ||
                BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd)) is not { Degree: 1 } spline)
                return false;
            var controls = spline.ControlPoints;
            var start = trim.IsReversed ? controls[^1] : controls[0];
            var end = trim.IsReversed ? controls[0] : controls[^1];
            if (i == 0)
                rotation = Array.IndexOf(corners, start);
            var side = (rotation + i) % 4;
            if (rotation < 0 || start != corners[side] || end != corners[(side + 1) % 4])
                return false;

            var alongU = start.Y == end.Y;
            var direction = Math.Sign(alongU ? end.X - start.X : end.Y - start.Y);
            var previous = direction * (alongU ? start.X : start.Y);
            for (var j = 0; j < controls.Length; j++)
            {
                var index = trim.IsReversed ? controls.Length - 1 - j : j;
                var point = controls[index];
                var station = direction * (alongU ? point.X : point.Y);
                if ((alongU ? point.Y != start.Y : point.X != start.X) || point.Z != 0 || station < previous ||
                    !spline.Weights.IsEmpty && !(spline.Weights[index] > 0))
                    return false;
                previous = station;
            }
        }
        return true;
    }
}
