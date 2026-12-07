// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts no_more_concave and round_end_curvature in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Checks a lower bound on the signed normal curvatures of a setback patch.</summary>
    /// <param name="patch">The single-span spline patch, tangent to the supports at its two V boundaries.</param>
    /// <param name="startSupport">The plane, cylinder, cone, or sphere at the start of V.</param>
    /// <param name="endSupport">The plane, cylinder, cone, or sphere at the end of V.</param>
    /// <param name="into">The finite nonzero direction used to choose the normals' side.</param>
    /// <param name="minimumCurvature">The finite negative lower bound in inverse model units.</param>
    /// <returns>True when certified, false when a lower curvature is found, or null when the certificate is inconclusive.</returns>
    /// <remarks>The certificate assumes the stated tangency and uses the supports' normal fields along the patch.</remarks>
    /// <exception cref="ArgumentNullException">A patch or support is null.</exception>
    /// <exception cref="ArgumentException">A support, direction, or patch is incompatible with the certificate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The minimum curvature is not finite and negative.</exception>
    public static bool? CertifySetbackConcavity(BSplineSurface patch, ISurface3d startSupport, ISurface3d endSupport,
        Vector3d into, double minimumCurvature)
    {
        ArgumentNullException.ThrowIfNull(patch);
        ArgumentNullException.ThrowIfNull(startSupport);
        ArgumentNullException.ThrowIfNull(endSupport);
        if (!(minimumCurvature < 0 && double.IsFinite(minimumCurvature)))
            throw new ArgumentOutOfRangeException(nameof(minimumCurvature));
        if (!into.TryNormalizeDirection(out var direction))
            throw new ArgumentException("The direction must be finite and nonzero.", nameof(into));
        var result = SetbackCurvedCurvature.Certify(SetbackBezierNet.FromSurface(patch),
            ReadFace(startSupport), ReadFace(endSupport), direction, minimumCurvature);
        return result switch
        {
            BernsteinSign.Nonnegative => true,
            BernsteinSign.NegativeWitness => false,
            _ => null,
        };

        SetbackFace ReadFace(ISurface3d support)
        {
            if (support is not PlanarSurface3d plane)
                return new(support, direction);
            if (!TryReadPlaneNormal(plane, out var normal))
                throw new ArgumentException("A support plane must have a finite normal.", nameof(support));
            return new(support, normal);
        }
    }

    /// <summary>Bounds the least signed normal curvature along a circular section at the end of a round.</summary>
    /// <param name="round">The round's spline with a single Bézier span in the section direction.</param>
    /// <param name="along">The axis that runs along the rails.</param>
    /// <param name="end">The rail parameter of the section.</param>
    /// <param name="into">The finite nonzero direction used to choose the normals' side.</param>
    /// <param name="retainedSide">The side of the section containing the retained round.</param>
    /// <returns>The lower curvature bound to the certificate's rounding tolerance, or zero for a section with no concave directions.</returns>
    /// <exception cref="ArgumentNullException">The round is null.</exception>
    /// <exception cref="ArgumentException">The direction, chart, or end section is incompatible with the certificate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The retained side is invalid.</exception>
    /// <exception cref="ArithmeticException">The lower bound could not be certified.</exception>
    public static double GetSetbackRoundEndCurvature(BSplineSurface round, SurfaceParameterAxis along, double end,
        Vector3d into, SplineKnotSide retainedSide = SplineKnotSide.Right)
    {
        ArgumentNullException.ThrowIfNull(round);
        if (retainedSide is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(retainedSide));
        if (!into.TryNormalizeDirection(out var direction))
            throw new ArgumentException("The direction must be finite and nonzero.", nameof(into));
        var section = SetbackCorner.ReadEndSection(new(round, along, end, CornerAbove: retainedSide == SplineKnotSide.Left), 2);
        return SetbackCurvedCurvature.ReadRoundBound(section, direction);
    }
}

internal static partial class SetbackCurvedCurvature
{
    private const int Depth = SetbackPatchConvexity.GraphSubdivisionDepth;

    internal static BernsteinSign Certify(SetbackBezierNet net, SetbackFace start, SetbackFace end, Vector3d into, double k)
        => Certify(net, start, end, into, k, SetbackCurvedRounding.Plain);

    internal static BernsteinSign Certify(SetbackBezierNet net, SetbackFace start, SetbackFace end, Vector3d into, double k,
        SetbackCurvedRounding rounding)
    {
        var products = new BernsteinTensor.Products();
        var h = net.ReadHomogeneousCoordinates();
        var (normal, scale) = ReadNormalField(h, start, end, into, products);
        var orientation = SetbackPatchConvexity.ReadFieldDeterminant(h, normal, products);
        var sign = rounding.ReadOrientation(orientation);
        if (sign == 0)
            return BernsteinSign.Undetermined;

        var curvature = SetbackPatchConvexity.ReadCurvature(net, into);
        BernsteinTensor[] second = [curvature.L, curvature.M, curvature.N];
        var metric = ReadFirstForm(h, products);
        var areaSquared = ReadDeterminant(metric, products);
        var w2 = products.Multiply(h[3], h[3]);
        var denominator = products.Multiply(w2, products.Multiply(orientation, orientation))
            .AddScaled(1, products.Multiply(products.Multiply(scale, scale), areaSquared));
        var bend = products.Multiply(denominator, products.Multiply(w2, h[3]));
        var lift = products.Multiply(products.Multiply(orientation, scale), areaSquared);
        var entries = new BernsteinTensor[3];
        Span<double> termScale = stackalloc double[3];
        for (var i = 0; i < entries.Length; i++)
        {
            var a = products.Multiply(bend, second[i]);
            var b = products.Multiply(lift, metric[i]);
            termScale[i] = a.MaximumMagnitude() + 2 * Math.Abs(k) * b.MaximumMagnitude();
            entries[i] = a.AddScaled(-2 * k, b);
        }
        return CheckPositiveSemidefinite(entries, termScale, sign, products, rounding);
    }

    private static (BernsteinTensor[] Normal, BernsteinTensor Scale) ReadNormalField(BernsteinTensor[] h,
        SetbackFace start, SetbackFace end, Vector3d into, BernsteinTensor.Products products)
    {
        var (a, da) = ReadSupport(start, atEnd: false);
        var (b, db) = ReadSupport(end, atEnd: true);
        var lo = products.Multiply(new BernsteinTensor(0, 1, [1, 0]), db);
        var hi = products.Multiply(new BernsteinTensor(0, 1, [0, 1]), da);
        var field = new BernsteinTensor[3];
        for (var i = 0; i < 3; i++)
            field[i] = products.Multiply(lo, a[i]).AddScaled(1, products.Multiply(hi, b[i]));
        return (field, products.Multiply(da, db));

        (BernsteinTensor[] Normal, BernsteinTensor Scale) ReadSupport(SetbackFace face, bool atEnd)
        {
            BernsteinTensor[] normal;
            BernsteinTensor factor;
            if (face.Surface is PlanarSurface3d)
            {
                var n = face.OutwardNormal;
                normal = [BernsteinTensor.Constant(n.X), BernsteinTensor.Constant(n.Y), BernsteinTensor.Constant(n.Z)];
                factor = BernsteinTensor.Constant(1);
            }
            else if (face.Surface is SphereSurface3d sphere)
            {
                normal = RelativeCoordinates(h, sphere.Frame.Origin);
                factor = h[3].Scale(sphere.Radius);
            }
            else
            {
                var (frame, radius, slope) = face.Surface switch
                {
                    CylinderSurface3d cylinder => (cylinder.Frame, cylinder.Radius, 0d),
                    ConeSurface3d cone => (cone.Frame, cone.RadiusAtOrigin, cone.Slope),
                    _ => throw new ArgumentException("Unsupported curvature field."),
                };
                var offset = RelativeCoordinates(h, frame.Origin);
                var axis = frame.ZAxis;
                var height = offset[0].Scale(axis.X).AddScaled(axis.Y, offset[1]).AddScaled(axis.Z, offset[2]);
                var radial = h[3].Scale(radius).AddScaled(slope, height);
                var axial = height.AddScaled(slope, radial);
                normal = [offset[0].AddScaled(-axis.X, axial), offset[1].AddScaled(-axis.Y, axial), offset[2].AddScaled(-axis.Z, axial)];
                factor = radial.Scale(Math.Sqrt(1 + slope * slope));
            }
            var middle = new Vector3d(ReadColumnMidpoint(normal[0], atEnd), ReadColumnMidpoint(normal[1], atEnd),
                ReadColumnMidpoint(normal[2], atEnd));
            if (middle.Dot(into) < 0)
                normal = Array.ConvertAll(normal, component => component.Scale(-1));
            return (normal, factor);
        }
    }

    private static double ReadColumnMidpoint(BernsteinTensor tensor, bool atEnd)
    {
        var work = new double[tensor.DegreeU + 1];
        var v = atEnd ? tensor.DegreeV : 0;
        for (var i = 0; i < work.Length; i++)
            work[i] = tensor[i, v];
        for (var remaining = work.Length - 1; remaining > 0; remaining--)
        for (var i = 0; i < remaining; i++)
            work[i] = .5 * (work[i] + work[i + 1]);
        return work[0];
    }

    private static BernsteinTensor[] RelativeCoordinates(BernsteinTensor[] h, Point3d origin) =>
        [h[0].AddScaled(-origin.X, h[3]), h[1].AddScaled(-origin.Y, h[3]), h[2].AddScaled(-origin.Z, h[3])];

    private static BernsteinTensor[] ReadFirstForm(BernsteinTensor[] h, BernsteinTensor.Products products)
    {
        var u = ReadTangent(SurfaceParameterAxis.U);
        var v = ReadTangent(SurfaceParameterAxis.V);
        return [Dot(u, u), Dot(u, v), Dot(v, v)];

        BernsteinTensor[] ReadTangent(SurfaceParameterAxis axis)
        {
            var dw = h[3].Differentiate(axis);
            var result = new BernsteinTensor[3];
            for (var i = 0; i < result.Length; i++)
                result[i] = products.Multiply(h[3], h[i].Differentiate(axis)).AddScaled(-1, products.Multiply(dw, h[i]));
            return result;
        }

        BernsteinTensor Dot(BernsteinTensor[] a, BernsteinTensor[] b) =>
            products.Multiply(a[0], b[0]).AddScaled(1, products.Multiply(a[1], b[1])).AddScaled(1, products.Multiply(a[2], b[2]));
    }

    private static BernsteinTensor ReadDeterminant(BernsteinTensor[] entries, BernsteinTensor.Products products) =>
        products.Multiply(entries[0], entries[2]).AddScaled(-1, products.Multiply(entries[1], entries[1]));

    private static BernsteinSign CheckPositiveSemidefinite(BernsteinTensor[] entries, ReadOnlySpan<double> scale, int sign,
        BernsteinTensor.Products products, SetbackCurvedRounding rounding)
    {
        var l = entries[0].Scale(sign).CheckNonnegative(rounding.Slack(scale[0]), Depth);
        if (l == BernsteinSign.NegativeWitness)
            return l;
        var n = entries[2].Scale(sign).CheckNonnegative(rounding.Slack(scale[2]), Depth);
        if (n == BernsteinSign.NegativeWitness)
            return n;
        var determinant = ReadDeterminant(entries, products)
            .CheckNonnegative(rounding.Slack(scale[0] * scale[2] + scale[1] * scale[1]), Depth);
        if (determinant == BernsteinSign.NegativeWitness || l == BernsteinSign.Nonnegative && n == BernsteinSign.Nonnegative)
            return determinant;
        return BernsteinSign.Undetermined;
    }
}
