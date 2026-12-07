// Adapts analytic STEP support selection and face sense from SolidCore's solidcore-step/src/write/topology.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private static ISurface3d? ReadCertifiedAnalyticLabel(BSplineSurface form, SurfaceRecord label, double distanceUncertainty)
    {
        var analytic = label switch
        {
            CylinderSurfaceRecord cylinder when TryReadFrame(cylinder.Frame, false, out var frame) =>
                (ISurface3d)new CylinderSurface3d(frame, cylinder.Radius),
            SphereSurfaceRecord sphere when TryReadFrame(sphere.Frame, false, out var frame) =>
                new SphereSurface3d(frame, sphere.Radius),
            ConeSurfaceRecord cone when StepGeometryReader.IsStepConeHalfAngle(cone.HalfAngleRadians) &&
                TryReadFrame(cone.Frame, cone.HalfAngleRadians < 0, out var frame) =>
                new ConeSurface3d(frame, cone.RadiusAtOrigin, Math.Abs(cone.HalfAngleRadians)),
            TorusSurfaceRecord torus when torus.MajorRadius - torus.MinorRadius > distanceUncertainty &&
                TryReadFrame(torus.Frame, false, out var frame) => new TorusSurface3d(frame, torus.MajorRadius, torus.MinorRadius),
            _ => null,
        };
        return analytic is not null && form.LiesOnAnalyticSupport(analytic) ? analytic : null;
    }

    private static bool TryReadFrame(FrameRecord record, bool reverseAxis, out Frame3d frame)
    {
        frame = default;
        return Frame3d.TryReadOrthonormalAxes(Read(record.Origin), ReadVector(record.XAxis), ReadVector(record.YAxis), out var source) &&
            Frame3d.TryCreateFromStep(source.Origin, source.ZAxis.Scale(reverseAxis ? -1 : 1), source.XAxis, out frame);
    }

    private static bool TryReadAnalyticSense(FaceRecord face, BSplineSurface form, ISurface3d support, out bool reversesNormal)
    {
        var domain = face.ModeledDomain ?? new(form.DomainU.Start, form.DomainV.Start, form.DomainU.End, form.DomainV.End);
        reversesNormal = false;
        Point3d point;
        Vector3d du, dv;
        try
        {
            (point, du, dv) = form.EvaluateWithDerivatives(double.Lerp(domain.UStart, domain.UEnd, .5),
                double.Lerp(domain.VStart, domain.VEnd, .5));
        }
        catch (ArithmeticException)
        {
            return false;
        }
        if (!du.TryNormalizeDirection(out var tangentU) || !dv.TryNormalizeDirection(out var tangentV))
            return false;

        var outward = support switch
        {
            CylinderSurface3d cylinder => Radial(cylinder.Frame, point),
            ConeSurface3d cone => Radial(cone.Frame, point),
            SphereSurface3d sphere => point.OffsetFrom(sphere.Frame.Origin),
            TorusSurface3d torus => TorusOutward(torus, point),
            _ => default,
        };
        if (!outward.TryNormalizeDirection(out var direction))
            return false;
        var orientation = tangentU.Cross(tangentV).Dot(direction);
        reversesNormal = orientation < 0;
        return double.IsFinite(orientation) && orientation != 0;
    }

    private static Vector3d Radial(Frame3d frame, Point3d point)
    {
        var offset = point.OffsetFrom(frame.Origin);
        var axis = frame.ZAxis;
        return offset.Subtract(axis.Scale(offset.Dot(axis)));
    }

    private static Vector3d TorusOutward(TorusSurface3d torus, Point3d point) =>
        Radial(torus.Frame, point).TryNormalizeDirection(out var radial)
            ? point.OffsetFrom(torus.Frame.Origin).Subtract(radial.Scale(torus.MajorRadius))
            : default;
}
