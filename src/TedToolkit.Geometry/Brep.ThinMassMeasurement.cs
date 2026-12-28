// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cancelling_turn, turned_pass and Turn::back in mass/integrator/properties.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double MassCancellationFactor = 100;
    private const double ThinAreaSpreadRatio = 1e-2;
    private const double MassAxisSnapCosine = 1 - 1e-6;

    private void TryIntegrateTurnedMass(double relativeTolerance, FaceIntegral integral, Bounds3d bounds,
        ReadOnlySpan<int> signs, Span<CompensatedSum> total, MassWorkScope work)
    {
        try
        {
            if (ReadThinMassTurn(relativeTolerance, bounds, signs, work) is not { } turn)
                return;

            work.Counters?.RecordTurnedPass();
            // Turn the geometry itself about the integration origin. Pointwise rotation of an evaluated
            // surface would expose the thin direction to the rounding of each model-space evaluation.
            var origin = bounds.Min.Midpoint(bounds.Max);
            var copy = Transform(turn.About(origin), preserveTolerances: true);
            Span<CompensatedSum> turned = stackalloc CompensatedSum[total.Length];
            turned.Clear();
            copy.IntegrateMaterialBoundaryPass(relativeTolerance, integral, bounds, signs, turned, work);
            if (integral == FaceIntegral.MassProperties)
                turn.Back(turned);
            foreach (var value in turned)
                if (!double.IsFinite(value.Value))
                    return;
            turned.CopyTo(total);
        }
        catch (Exception error) when (error is not BrepMassWorkLimitException &&
            error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            // The first measure remains usable if the optional second pass cannot be completed.
        }
    }

    private MassMeasurementTurn? ReadThinMassTurn(double relativeTolerance, Bounds3d bounds, ReadOnlySpan<int> signs,
        MassWorkScope work)
    {
        // Area moments are stable even when the volume summands cancel. They use the same
        // normalization as the first volume pass, and are needed only for a cancelling body.
        Span<CompensatedSum> areaMoments = stackalloc CompensatedSum[10];
        areaMoments.Clear();
        Span<double> measured = stackalloc double[areaMoments.Length];
        for (var i = 0; i < signs.Length; i++)
        {
            work.Poll();
            if (signs[i] == 0)
                continue;
            new FaceIntegration(this, _faces[i], relativeTolerance, FaceIntegral.AreaMoments, bounds, work: work)
                .MeasureNormalized(measured);
            var weight = Math.CopySign(Math.Abs((double)signs[i]), measured[0]);
            for (var component = 0; component < measured.Length; component++)
                areaMoments[component].Add(weight * measured[component]);
        }

        var area = areaMoments[0].Value;
        if (!(area > 0 && double.IsFinite(area)))
            return null;
        var cx = areaMoments[1].Value / area;
        var cy = areaMoments[2].Value / area;
        var cz = areaMoments[3].Value / area;
        var xx = areaMoments[4].Value / area - cx * cx;
        var yy = areaMoments[5].Value / area - cy * cy;
        var zz = areaMoments[6].Value / area - cz * cz;
        var yz = areaMoments[7].Value / area - cy * cz;
        var zx = areaMoments[8].Value / area - cz * cx;
        var xy = areaMoments[9].Value / area - cx * cy;
        var scale = Math.Max(Math.Max(Math.Abs(xx), Math.Abs(yy)), Math.Max(Math.Abs(zz),
            Math.Max(Math.Abs(yz), Math.Max(Math.Abs(zx), Math.Abs(xy)))));
        if (!(scale > 0 && double.IsFinite(scale)))
            return null;

        // Uniform scaling of the covariance preserves its eigenvectors and the eigenvalue ratio.
        var covariance = new DenseMatrix(3, 3, [xx / scale, xy / scale, zx / scale,
            xy / scale, yy / scale, yz / scale, zx / scale, yz / scale, zz / scale]);
        Span<double> eigenvalues = stackalloc double[3];
        Span<Vector3d> eigenvectors = stackalloc Vector3d[3];
        if (!covariance.TryGetEigenvectors3x3(eigenvalues, eigenvectors) ||
            !(eigenvalues[0] < ThinAreaSpreadRatio * eigenvalues[1]) || !eigenvectors[0].TryNormalizeDirection(out var thin))
            return null;

        // Snap to an exact support direction when it agrees with the least principal axis of the area.
        var bestDot = MassAxisSnapCosine;
        var snapped = thin;
        foreach (var face in _faces)
        {
            if (ReadMassSupportAxis(face) is not { } axis || !axis.TryNormalizeDirection(out var unit))
                continue;
            var dot = unit.Dot(thin);
            if (dot < 0)
            {
                unit = unit.Scale(-1);
                dot = -dot;
            }
            if (dot >= bestDot && dot > MassAxisSnapCosine)
            {
                snapped = unit;
                bestDot = dot;
            }
        }
        thin = snapped;
        if (!thin.IsFinite || Math.Abs(thin.Z) > 1 - 1e-12)
            return null;

        // Start with the coordinate direction having the smallest component along the thin axis.
        var (ax, ay, az) = (Math.Abs(thin.X), Math.Abs(thin.Y), Math.Abs(thin.Z));
        Vector3d off = ax <= ay && ax <= az ? new(1, 0, 0) : ay <= az ? new(0, 1, 0) : new(0, 0, 1);
        return off.Cross(thin).TryNormalizeDirection(out var first) ? new(first, thin.Cross(first), thin) : null;
    }

    private static Vector3d? ReadMassSupportAxis(BrepFace face)
    {
        if (face.Plane is { } plane)
            return plane.AxisU.Cross(plane.AxisV);
        switch (face.SurfaceLabel)
        {
            case CylinderFaceLabel cylinder:
                return cylinder.Frame.ZAxis;
            case ConeFaceLabel cone:
                return cone.Frame.ZAxis;
            case RevolutionFaceLabel revolution:
                return revolution.Revolution.Placement.Transform(revolution.Revolution.AxisDirection);
        }

        // Rotational sweep caps can be held as affine two-by-two spline charts in the managed kernel.
        if (face.Surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } surface)
            return null;
        try
        {
            return AffineSurfaceChart.TryCreate(surface, out var chart) ? chart.Frame.ZAxis : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    // Rows of the rotation taking the thin direction to z. The integration origin and scale stay fixed.
    private readonly record struct MassMeasurementTurn(Vector3d X, Vector3d Y, Vector3d Z)
    {
        internal Transform3d About(Point3d origin)
        {
            var point = origin.OffsetFrom(default);
            var translation = point.Subtract(new(X.Dot(point), Y.Dot(point), Z.Dot(point)));
            return new(translation.AsPoint(), new(X.X, Y.X, Z.X), new(X.Y, Y.Y, Z.Y), new(X.Z, Y.Z, Z.Z));
        }

        internal void Back(Span<CompensatedSum> moments)
        {
            var first = VectorBack(new(moments[2].Value, moments[3].Value, moments[4].Value));
            var diag = new Vector3d(moments[5].Value, moments[6].Value, moments[7].Value);
            var off = new Vector3d(moments[8].Value, moments[9].Value, moments[10].Value);

            // R^T T R, where T is the symmetric tensor of the centered geometric second moments.
            var u0 = X.Scale(diag.X).Add(Y.Scale(off.Z)).Add(Z.Scale(off.Y));
            var u1 = X.Scale(off.Z).Add(Y.Scale(diag.Y)).Add(Z.Scale(off.X));
            var u2 = X.Scale(off.Y).Add(Y.Scale(off.X)).Add(Z.Scale(diag.Z));
            diag = new(X.X * u0.X + Y.X * u1.X + Z.X * u2.X,
                X.Y * u0.Y + Y.Y * u1.Y + Z.Y * u2.Y,
                X.Z * u0.Z + Y.Z * u1.Z + Z.Z * u2.Z);
            off = new(X.Y * u0.Z + Y.Y * u1.Z + Z.Y * u2.Z,
                X.Z * u0.X + Y.Z * u1.X + Z.Z * u2.X,
                X.X * u0.Y + Y.X * u1.Y + Z.X * u2.Y);

            Set(moments[2..5], first);
            Set(moments[5..8], diag);
            Set(moments[8..11], off);
        }

        private Vector3d VectorBack(Vector3d value) => X.Scale(value.X).Add(Y.Scale(value.Y)).Add(Z.Scale(value.Z));

        private static void Set(Span<CompensatedSum> destination, Vector3d moment)
        {
            destination.Clear();
            destination[0].Add(moment.X);
            destination[1].Add(moment.Y);
            destination[2].Add(moment.Z);
        }
    }
}
