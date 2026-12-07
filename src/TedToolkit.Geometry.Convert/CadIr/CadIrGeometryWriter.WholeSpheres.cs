using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private readonly record struct WholeSphere(SphereSurface3d Surface, int FirstPole, int SecondPole, bool ReversesNormal);

    private static WholeSphere? TryDescribeWholeSphere(BrepRecord record, FaceRecord face, double tolerance)
    {
        if (face.SurfaceLabel is not SphereSurfaceRecord sphere || face.Surface is not { } form || face.Loops.Length != 1)
            return null;
        var loop = record.Loops[face.Loops[0]];
        if (loop.Trims.Length != 4)
            return null;
        var poles = loop.Trims.Where(trim => trim.SingularVertex.HasValue).Select(trim => trim.SingularVertex!.Value).ToArray();
        var meridians = loop.Trims.Where(trim => trim.Edge.HasValue).ToArray();
        if (poles.Length != 2 || meridians.Length != 2 || meridians[0].Edge != meridians[1].Edge ||
            meridians[0].IsReversed == meridians[1].IsReversed ||
            record.Loops.Sum(loop => loop.Trims.Count(trim => trim.Edge == meridians[0].Edge)) != 2)
            return null;

        var frame = ReadFrame(sphere.Frame);
        var analytic = new SphereSurface3d(frame, sphere.Radius);
        var spline = SurfaceConverter.ReadSpline(form);
        var domain = new FaceDomainRecord(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End);
        if (face.ModeledDomain is { } modeled && modeled != domain)
            return null;
        // The canonical full chart proves a single cover between the two pole loops.
        var canonical = SurfaceSplineForm.Create(new SphereFaceLabel(frame, sphere.Radius),
            new(0, -Math.PI / 2, Math.Tau, Math.PI / 2)).Spline;
        if (!SameSpline(spline, canonical))
            return null;

        var first = Read(record.Vertices[poles[0]].Point);
        var second = Read(record.Vertices[poles[1]].Point);
        var south = frame.Origin.Along(frame.ZAxis, -sphere.Radius);
        var north = frame.Origin.Along(frame.ZAxis, sphere.Radius);
        var reach = Math.Max(tolerance, face.Tolerance);
        if (!(Near(first, south) && Near(second, north)) && !(Near(first, north) && Near(second, south)))
            return null;

        var mid = spline.EvaluateWithDerivatives(domain.UStart * .5 + domain.UEnd * .5, domain.VStart * .5 + domain.VEnd * .5);
        var side = mid.DerivativeU.Cross(mid.DerivativeV).Dot(mid.Point.OffsetFrom(frame.Origin));
        return double.IsFinite(side) && side != 0 ? new(analytic, poles[0], poles[1], side < 0) : null;

        bool Near(Point3d point, Point3d pole) => point.OffsetFrom(pole).Length <= reach;
    }

    private static bool SameSpline(BSplineSurface first, BSplineSurface second) =>
        first.DegreeU == second.DegreeU && first.DegreeV == second.DegreeV &&
        first.KnotsU.SequenceEqual(second.KnotsU) && first.KnotsV.SequenceEqual(second.KnotsV) &&
        first.ControlPoints.SequenceEqual(second.ControlPoints) && first.Weights.SequenceEqual(second.Weights);
}
