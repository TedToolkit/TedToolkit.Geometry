// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/from_parameters.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    /// <summary>Builds an exact spline support for a rectangle in a portable surface's parameter chart.</summary>
    /// <param name="surface">A plane, cylinder, cone, sphere, torus, or positive-weight spline definition.</param>
    /// <param name="domain">A finite, increasing rectangle in record coordinates, using radians for angles.</param>
    /// <returns>The spline, its modeled window, and the mapping from the record's coordinates.</returns>
    /// <remarks>Planes require square axes. Cones use the nappe reached above the apex. A toroidal chart
    /// keeps its signed major radius. Angular directions span at most a full turn and keep the requested seam.
    /// A spline keeps its original chart. If the window reaches exterior stored knots, the first or last
    /// active span continues to the required boundary.</remarks>
    /// <exception cref="ArgumentNullException">The definition is null.</exception>
    /// <exception cref="ArgumentException">The definition, domain, or resulting parameterization is invalid.</exception>
    /// <exception cref="ArithmeticException">The requested form exceeds double precision.</exception>
    /// <exception cref="NotSupportedException">The record requires a separately authored form.</exception>
    public static SurfaceRecordForm ToKernelForm(SurfaceRecord surface, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The form requires finite positive ranges.");

        return surface switch
        {
            PlanarSurfaceRecord plane => MakePlaneForm(ReadPlane(plane), domain),
            CylinderSurfaceRecord cylinder => MakeCylinderForm(cylinder, domain),
            ConeSurfaceRecord cone => MakeConeForm(cone, domain),
            SphereSurfaceRecord sphere => MakeSphereForm(sphere, domain),
            TorusSurfaceRecord torus => MakeTorusForm(torus, domain),
            SplineSurfaceRecord spline => MakeSplineForm((BSplineSurface)ToKernel(spline), domain),
            HomogeneousSplineSurfaceRecord spline => MakeSplineForm(ReadPositiveSpline(spline), domain),
            _ => throw new NotSupportedException($"A bounded spline form cannot be constructed from a {surface.GetType().Name}."),
        };
    }

    private static SurfaceRecordForm MakePlaneForm(PlanarSurface3d plane, Bounds2d domain)
    {
        var u = plane.AxisU;
        var v = plane.AxisV;
        var (lu, lv) = (u.Length, v.Length);
        if (!(double.IsFinite(lu) && double.IsFinite(lv) &&
              u.TryNormalizeDirection(out var unitU) && v.TryNormalizeDirection(out var unitV) &&
              Math.Abs(unitU.Dot(unitV)) <= CertifiedGeometry.Gamma(3)))
            throw new ArgumentException("The plane requires finite perpendicular parameter axes.", nameof(plane));

        // The native placement preserves axes already unit to its normalization tolerance.
        const double placementUnitTolerance = 1e-14;
        var scale = new Vector2d(Math.Abs(u.Dot(u) - 1) <= placementUnitTolerance ? 1 : lu,
            Math.Abs(v.Dot(v) - 1) <= placementUnitTolerance ? 1 : lv);
        if (!Frame3d.TryReadOrthonormalAxes(plane.Origin, scale.X == 1 ? u : unitU, scale.Y == 1 ? v : unitV, out var frame))
            throw new ArgumentException("The plane frame cannot be represented.", nameof(plane));
        var mapped = new Bounds2d(domain.Min.X * scale.X, domain.Min.Y * scale.Y, domain.Max.X * scale.X, domain.Max.Y * scale.Y);
        return CheckForm(new(BSplineSurface.CreatePlanePatch(frame, mapped), domain, mapped, scale), plane.Evaluate);
    }

    private static SurfaceRecordForm MakeCylinderForm(CylinderSurfaceRecord record, Bounds2d domain)
    {
        RequireSurfaceTurn(domain.U);
        var frame = ReadFormFrame(record.Frame);
        var support = new CylinderSurface3d(frame, record.Radius);
        var height = domain.Min.Y;
        var shifted = frame.Translate(frame.ZAxis.Scale(height));
        var form = SurfaceSplineForm.CreateWithAuthoredSeam(new CylinderFaceLabel(shifted, record.Radius),
            new(domain.Min.X, 0, domain.Max.X, domain.Height));
        if (!form.Spline.LiesOnAnalyticSupport(support))
            throw new ArgumentException("The form cannot be certified on the cylinder.", nameof(record));
        return CheckForm(new(form, domain, height), support.Evaluate);
    }

    private static SurfaceRecordForm MakeConeForm(ConeSurfaceRecord record, Bounds2d domain)
    {
        RequireSurfaceTurn(domain.U);
        var frame = ReadFormFrame(record.Frame);
        if (!(double.IsFinite(record.RadiusAtOrigin) && record.HalfAngleRadians > 0 && record.HalfAngleRadians < Math.PI / 2))
            throw new ArgumentException("The cone requires a finite origin radius and a positive half angle below π/2.", nameof(record));

        var slope = Math.Tan(record.HalfAngleRadians);
        var apex = -record.RadiusAtOrigin / slope;
        var height = domain.Min.Y;
        var fromApex = height - apex;
        var rounding = CertifiedGeometry.Gamma(4) * Math.Abs(apex) + CertifiedGeometry.Gamma(4) * Math.Abs(height);
        if (!double.IsFinite(apex) || fromApex < -rounding || !(domain.Max.Y > apex))
            throw new ArgumentOutOfRangeException(nameof(domain), "The cone window reaches past its apex or has no height above it.");

        var radius = Math.Max(0, fromApex) * slope;
        var start = Math.Max(apex, height);
        var shifted = frame.Translate(frame.ZAxis.Scale(start));
        var form = SurfaceSplineForm.CreateWithAuthoredSeam(new ConeFaceLabel(shifted, radius, record.HalfAngleRadians),
            new(domain.Min.X, 0, domain.Max.X, domain.Max.Y - start));
        if (!form.Spline.LiesOnCone(frame, record.RadiusAtOrigin, slope))
            throw new ArgumentException("The form cannot be certified on the cone.", nameof(record));
        return CheckForm(new(form, domain, start),
            (u, v) => RadialSurfaceEvaluation.Linear(frame, u, v, record.RadiusAtOrigin, slope).Point);
    }

    private static SurfaceRecordForm MakeSphereForm(SphereSurfaceRecord record, Bounds2d domain)
    {
        RequireSurfaceTurn(domain.U);
        const double pole = Math.PI / 2;
        var rounding = CertifiedGeometry.Gamma(2) * pole;
        if (domain.Min.Y < -pole - rounding || domain.Max.Y > pole + rounding)
            throw new ArgumentOutOfRangeException(nameof(domain), "The sphere latitude reaches past a pole.");
        var support = new SphereSurface3d(ReadFormFrame(record.Frame), record.Radius);
        var window = new Bounds2d(domain.Min.X, Math.Max(-pole, domain.Min.Y), domain.Max.X, Math.Min(pole, domain.Max.Y));
        return MakeRadialForm(support, new SphereFaceLabel(support.Frame, support.Radius), domain, window);
    }

    private static SurfaceRecordForm MakeTorusForm(TorusSurfaceRecord record, Bounds2d domain)
    {
        RequireSurfaceTurn(domain.U);
        RequireSurfaceTurn(domain.V);
        var phase = record.TubeStartRadians;
        var support = new ToroidalSurface3d(ReadFormFrame(record.Frame), record.MajorRadius, record.MinorRadius);
        var window = new Bounds2d(domain.Min.X, domain.Min.Y + phase, domain.Max.X, domain.Max.Y + phase);
        var label = new TorusFaceLabel(support.Frame, support.MajorRadius, support.MinorRadius, 0);
        var form = SurfaceSplineForm.CreateWithAuthoredSeam(label, window);
        if (!form.Spline.LiesOnAnalyticSupport(support))
            throw new ArgumentException("The form cannot be certified on the torus.", nameof(record));
        return CheckForm(new(form, domain, -phase), (u, v) => support.Evaluate(u, v + phase));
    }

    private static SurfaceRecordForm MakeRadialForm(ISurface3d support, IBrepFaceLabel label, Bounds2d domain, Bounds2d window)
    {
        var form = SurfaceSplineForm.CreateWithAuthoredSeam(label, window);
        if (!form.Spline.LiesOnAnalyticSupport(support))
            throw new ArgumentException("The form cannot be certified on the analytic support.", nameof(support));
        return CheckForm(new(form, domain), support.Evaluate);
    }

    private static SurfaceRecordForm MakeSplineForm(BSplineSurface spline, Bounds2d domain)
    {
        var stored = new Bounds2d(spline.KnotsU[0], spline.KnotsV[0], spline.KnotsU[^1], spline.KnotsV[^1]);
        if (!stored.Contains(domain.Min) || !stored.Contains(domain.Max))
            throw new ArgumentOutOfRangeException(nameof(domain), "The window must be inside the stored spline knots.");

        spline = spline.ContinueEndpointSpanTo(domain.Min.X, SurfaceParameterAxis.U)
            .ContinueEndpointSpanTo(domain.Max.X, SurfaceParameterAxis.U)
            .ContinueEndpointSpanTo(domain.Min.Y, SurfaceParameterAxis.V)
            .ContinueEndpointSpanTo(domain.Max.Y, SurfaceParameterAxis.V);
        return new(spline, domain, domain, new(1, 1));
    }

    private static BSplineSurface ReadPositiveSpline(HomogeneousSplineSurfaceRecord record)
    {
        record.ValidateStructure();
        var points = new Point3d[record.Controls.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var (p, weight) = record.Controls[i];
            if (!(double.IsFinite(weight) && weight > 0))
                throw new ArgumentException("The homogeneous spline form requires positive finite weights.", nameof(record));
            points[i] = new(p.X / weight, p.Y / weight, p.Z / weight);
            weights[i] = weight;
        }
        return BSplineSurface.CreateUnclamped(record.DegreeU, record.DegreeV, points, record.KnotsU.AsSpan(),
            record.KnotsV.AsSpan(), weights);
    }

    private static Frame3d ReadFormFrame(FrameRecord record)
    {
        var frame = ReadFrame(record);
        const double tolerance = 1.7763568394002505e-15;
        if (Math.Abs(frame.XAxis.Length - 1) > tolerance || Math.Abs(frame.YAxis.Length - 1) > tolerance ||
            Math.Abs(frame.XAxis.Dot(frame.YAxis)) > tolerance)
            throw new ArgumentException("The frame axes must be unit and perpendicular to rounding.", nameof(record));
        return frame;
    }

    private static void RequireSurfaceTurn(ParameterInterval interval)
    {
        var gamma = CertifiedGeometry.Gamma(2);
        var rounding = Math.Max(gamma * Math.Tau, gamma * Math.Abs(interval.Min) + gamma * Math.Abs(interval.Max));
        if (interval.Length - Math.Tau > rounding)
            throw new ArgumentOutOfRangeException(nameof(interval), "The angular range exceeds one turn.");
    }

    private static SurfaceRecordForm CheckForm(SurfaceRecordForm form, Func<double, double, Point3d> evaluate)
    {
        var spline = form.Spline;
        var size = 0d;
        foreach (var control in spline.ControlPoints)
            size = Math.Max(size, control.MaximumMagnitude);
        var allowance = CertifiedGeometry.Gamma(32 * (spline.DegreeU + spline.DegreeV + 3));
        var domain = form.RecordDomain;
        foreach (var u in new[] { domain.Min.X, domain.U.Midpoint, domain.Max.X })
            foreach (var v in new[] { domain.Min.Y, domain.V.Midpoint, domain.Max.Y })
            {
                var uv = form.ToSplineParameters(new(u, v));
                var expected = evaluate(u, v);
                var actual = spline.Evaluate(uv.X, uv.Y);
                var error = actual.OffsetFrom(expected).MaximumMagnitude;
                if (!(error <= allowance * Math.Max(size, expected.MaximumMagnitude)))
                    throw new ArgumentException("The form does not reproduce the record at its parameters.");
            }
        return form;
    }
}
