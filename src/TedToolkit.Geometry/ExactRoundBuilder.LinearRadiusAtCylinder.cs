// Adapts the law-radius retry cases of SolidCore WR-300. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryRoundAtCylinder(Brep body, LinearRadiusEdge law, double tolerance,
        [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        if (!TryReadCylinderBox(body, law, tolerance, out var box, out var placement, out var sourceFaces))
            return false;

        var (length, width, height, radius, startRadius, endRadius) = box;
        var slope = (endRadius - startRadius) / length;
        var farRadius = endRadius + slope * radius;
        var difference = farRadius - radius;
        var roundoff = 64 * (Math.BitIncrement(1) - 1) * Math.Max(radius, Math.Abs(farRadius));
        var exit = Math.Abs(difference) <= roundoff ? CylinderRoundExit.Tangent :
            difference > 0 ? CylinderRoundExit.EndPlane : CylinderRoundExit.TopArc;
        var lastAngle = exit == CylinderRoundExit.TopArc ? BoxRoundEndFit.Bisect(0, 1, q =>
        {
            var factor = 2 * radius / (1 + q * q);
            return factor * q * (q - slope) - endRadius;
        }) : 1;
        var station = length + 2 * radius * lastAngle / (1 + lastAngle * lastAngle);
        var stationRadius = endRadius + slope * (station - length);
        if (!(stationRadius > tolerance && Math.Max(startRadius, stationRadius) + tolerance < Math.Min(width, height)) ||
            (exit == CylinderRoundExit.TopArc && radius * (1 - lastAngle) <= tolerance) ||
            (exit == CylinderRoundExit.EndPlane && difference <= tolerance))
            return false;

        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
        if (!TryCreatePerimeterBand(default, new(station, 0, 0), x, y, z, x, x,
                station, startRadius, stationRadius, tolerance, out var cone))
            return false;
        var arc = new BSplineCurve(2, [new(length, 0, 0), new(length + radius, 0, 0), new(length + radius, radius, 0)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        var cylinder = BSplineSurface.CreateExtrusion(arc, z.Scale(height), SurfaceParameterAxis.U);
        var anchor = new Point3d(length, 0, 0);
        var scale = Math.Max(length + radius, Math.Max(height, Math.Max(width, placement.Origin.MaximumMagnitude)));
        var fitTolerance = tolerance - 256 * (Math.BitIncrement(1) - 1) * scale;
        if (!(fitTolerance > 0) ||
            !new RoundJunctionFit(cone.Band.Surface, cylinder, anchor, fitTolerance, Sample).TryBuild(out var junction))
            return false;

        var result = BrepPrimitives.CreateRoundAtCylinder(box, cone.Band, cylinder, junction, exit).Transform(placement);
        if (!result.IsManifoldSolid || result.Faces.Length != 8)
            return false;
        for (var i = 0; i < sourceFaces.Length; i++)
            if (body.GetFace(sourceFaces[i]).MassAttribute is { } attribute)
                result = result.WithFaceMassAttribute(new(i), attribute);
        rounded = CopyRoundEdgeAndVertexMassAttributes(body, result, tolerance);
        return true;

        JunctionSample Sample(double t)
        {
            // The half-angle chart makes sqrt(inset) regular at the cylinder's side contact.
            var q = t * lastAngle;
            var denominator = 1 + q * q;
            var radial = Math.Sqrt(2 * radius / denominator);
            var w = q * radial;
            var dw = lastAngle * radial / denominator;
            var dx = 2 * radius * q / denominator;
            var dxRate = 2 * radius * (1 - q * q) * lastAngle / (denominator * denominator);
            var inset = w * w;
            var insetRate = 2 * w * dw;
            var margin = Math.Max(0, endRadius + slope * dx - inset);
            if (t == 1 && exit != CylinderRoundExit.EndPlane)
                margin = 0;
            var diagonal = Math.Sqrt(2 * (1 + slope * slope));
            var linear = diagonal * w;
            var depthRoot = 2 * margin / (linear + double.Hypot(linear, 2 * Math.Sqrt(margin)));
            var rootRate = (slope * dxRate - insetRate - diagonal * dw * depthRoot) / (2 * depthRoot + linear);
            var depth = depthRoot * depthRoot;
            var depthRate = 2 * depthRoot * rootRate;
            var across = w / (w + depthRoot);
            var acrossRate = (dw * depthRoot - w * rootRate) / ((w + depthRoot) * (w + depthRoot));
            var halfWeight = Math.Sqrt(.5);
            var angularWeight = halfWeight + (1 - halfWeight) * q;
            var angle = q / angularWeight;
            var angleRate = halfWeight * lastAngle / (angularWeight * angularWeight);
            return new(new(dx, inset, depth), new(dxRate, insetRate, depthRate),
                new(across, t == 1 ? 1 : (length + dx) / station, 0), new(acrossRate, dxRate / station, 0),
                new(angle, depth / height, 0), new(angleRate, depthRate / height, 0));
        }
    }
}

internal readonly record struct CylinderRoundBox(double Length, double Width, double Height, double CylinderRadius,
    double StartRadius, double EndRadius);

internal enum CylinderRoundExit { TopArc, Tangent, EndPlane }
