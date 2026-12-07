// Adapts the oriented surface offset in SolidCore's solidcore-step/src/eval.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A surface displaced by a constant distance along the oriented unit normal of a basis surface.</summary>
/// <remarks>On a finite spline basis, an out-of-range parameter is clamped to its available chart.</remarks>
public sealed partial class OffsetSurface3d : ISurface3d
{
    /// <summary>Creates a signed offset in the basis parameterization.</summary>
    /// <param name="basis">The surface whose U-by-V normal supplies the offset direction.</param>
    /// <param name="distance">The finite signed offset distance.</param>
    /// <exception cref="ArgumentNullException">The basis is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance is nonfinite.</exception>
    /// <exception cref="ArgumentException">The basis would exceed the supported geometry nesting depth.</exception>
    public OffsetSurface3d(ISurface3d basis, double distance)
    {
        ArgumentNullException.ThrowIfNull(basis);
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        GeometryDepth = GeometryNesting.Include(basis, nameof(basis));
        Basis = basis;
        Distance = distance;
    }

    /// <summary>The surface from which the offset is measured.</summary>
    public ISurface3d Basis { get; }

    /// <summary>The signed distance along the oriented unit normal.</summary>
    public double Distance { get; }

    internal int GeometryDepth { get; }

    /// <inheritdoc />
    /// <exception cref="ArithmeticException">The normal is undefined or the point exceeds the finite range.</exception>
    public Point3d Evaluate(double u, double v)
    {
        var basis = SelectBasis(ref u, ref v);
        if (Distance == 0)
            return basis.Evaluate(u, v);
        var (point, du, dv) = basis.EvaluateWithDerivatives(u, v);
        var cross = ScaledVector3d.From(du).Cross(ScaledVector3d.From(dv));
        var length = cross.Length;
        if (length.IsZero)
            throw UndefinedNormal();
        return Displace(point, cross.Scale(ScaledNumber.From(1).Divide(length)), ScaledNumber.From(Distance));
    }

    /// <inheritdoc />
    /// <exception cref="ArithmeticException">The basis normal or an offset partial is undefined or nonfinite.</exception>
    /// <exception cref="NotSupportedException">The basis cannot supply the required second partials.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        var selected = SelectBasis(ref u, ref v);
        if (Distance == 0)
            return selected.EvaluateWithDerivatives(u, v);
        var basis = ReadFrame(selected, u, v);
        var (point, du, dv) = ApplyOffset(basis, Distance);
        return (point, du.ToVector(), dv.ToVector());
    }

    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateOffset(
        SurfaceDerivatives3d basis, double distance)
    {
        var (point, du, dv) = ApplyOffset(ReadFrame(basis), distance);
        return (point, du.ToVector(), dv.ToVector());
    }

    private static NormalFrame ReadFrame(ISurface3d surface, double u, double v)
    {
        if (surface is OffsetSurface3d offset)
        {
            var selected = offset.SelectBasis(ref u, ref v);
            var source = ReadFrame(selected, u, v);
            if (offset.Distance == 0)
                return source;
            var (point, uTangent, vTangent) = ApplyOffset(source, offset.Distance);
            // A regular parallel surface keeps the source normal up to a locally constant sign.
            var alignment = uTangent.Cross(vTangent).Dot(source.Normal);
            if (alignment.IsZero)
                throw UndefinedNormal();
            var sign = ScaledNumber.From(Math.Sign(alignment.Significand));
            return new(point, uTangent, vTangent, source.Normal.Scale(sign), source.NormalU.Scale(sign), source.NormalV.Scale(sign));
        }

        return ReadFrame(SurfaceDifferentials.EvaluateJet(surface, new(u, v)));
    }

    private static NormalFrame ReadFrame(SurfaceDerivatives3d jet)
    {
        var du = ScaledVector3d.From(jet.DerivativeU);
        var dv = ScaledVector3d.From(jet.DerivativeV);
        if (!ScaledSurfaceNormal.TryCreate(du, dv, ScaledVector3d.From(jet.DerivativeUU),
            ScaledVector3d.From(jet.DerivativeUV), ScaledVector3d.From(jet.DerivativeVV), out var normal))
            throw UndefinedNormal();
        return new(jet.Position, du, dv, normal.Normal, normal.U, normal.V);
    }

    private static (Point3d Point, ScaledVector3d U, ScaledVector3d V) ApplyOffset(NormalFrame basis, double signedDistance)
    {
        var distance = ScaledNumber.From(signedDistance);
        var point = Displace(basis.Point, basis.Normal, distance);
        var du = basis.U.Add(basis.NormalU.Scale(distance));
        var dv = basis.V.Add(basis.NormalV.Scale(distance));
        if (!du.ToVector().IsFinite || !dv.ToVector().IsFinite)
            throw new ArithmeticException("The offset surface partials exceed the finite range.");
        return (point, du, dv);
    }

    internal static Point3d Displace(Point3d point, ScaledVector3d normal, ScaledNumber distance)
    {
        var offset = ScaledVector3d.From(point.OffsetFrom(default)).Add(normal.Scale(distance)).ToVector().AsPoint();
        if (!offset.IsFinite)
            throw new ArithmeticException("The offset surface point exceeds the finite range.");
        return offset;
    }

    private static ArithmeticException UndefinedNormal() => new("The offset basis has no regular normal at the requested parameters.");

    private readonly record struct NormalFrame(Point3d Point, ScaledVector3d U, ScaledVector3d V,
        ScaledVector3d Normal, ScaledVector3d NormalU, ScaledVector3d NormalV);
}
