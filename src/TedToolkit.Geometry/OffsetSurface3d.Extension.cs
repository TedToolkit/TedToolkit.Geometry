// Adapts SolidCore's extend_surface and extend_from_base in surface/offset_surface.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Controls how a prepared offset basis grows.</summary>
public enum OffsetBasisExtensionMode
{
    /// <summary>Rebuilds from the original basis with power-of-two growth on the extendable sides.</summary>
    FromOriginal,

    /// <summary>Continues the current extension by an extra chart width on each side that needs to grow.</summary>
    FromCurrent,

    /// <summary>Continues a supported revolution with exact arcs and lines in its spline chart.</summary>
    ContinueAnalytically,
}

public sealed partial class OffsetSurface3d
{
    internal OffsetBasisExtension? BasisExtension { get; }

    internal OffsetSurface3d(ISurface3d basis, double distance, OffsetBasisExtension extension) : this(basis, distance) =>
        BasisExtension = extension;

    /// <summary>Gets the prepared spline, including any extension prepared on an inner offset.</summary>
    public BSplineSurface? ExtendedBasis => BasisExtension?.Extended ?? (Basis as OffsetSurface3d)?.ExtendedBasis;

    /// <summary>Prepares a continuation of the original spline basis for a UV window.</summary>
    /// <param name="window">The finite parameter rectangle to prepare, possibly a single point.</param>
    /// <param name="mode">The rule for growing the extension.</param>
    /// <param name="singularSides">The sides to clamp. Null uses the original basis's exact pole sides.</param>
    /// <returns>An offset with the prepared basis selection. Earlier instances can be used independently.</returns>
    /// <remarks>
    /// Periodic coordinates wrap to the available turn. Other coordinates beyond the prepared spline clamp.
    /// <see cref="SurfaceOfRevolution3d.CreateSplineOffset"/> supplies the analytic definition for exact continuation.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The window, mode, or side mask is invalid.</exception>
    /// <exception cref="NotSupportedException">The basis does not supply a control net or definition for the selected mode.</exception>
    /// <exception cref="ArithmeticException">The requested extension cannot be represented.</exception>
    public OffsetSurface3d PrepareBasisExtension(Bounds2d window, OffsetBasisExtensionMode mode = OffsetBasisExtensionMode.FromOriginal,
        SurfaceBoundarySides? singularSides = null)
    {
        if (!window.IsValid || !double.IsFinite(window.Min.X) || !double.IsFinite(window.Min.Y) ||
            !double.IsFinite(window.Max.X) || !double.IsFinite(window.Max.Y))
            throw new ArgumentOutOfRangeException(nameof(window));
        if (mode is not (OffsetBasisExtensionMode.FromOriginal or OffsetBasisExtensionMode.FromCurrent or OffsetBasisExtensionMode.ContinueAnalytically))
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (singularSides is { } sides && (sides & ~SurfaceBoundarySides.All) != 0)
            throw new ArgumentOutOfRangeException(nameof(singularSides));
        if (Basis is OffsetSurface3d inner)
        {
            var prepared = inner.PrepareBasisExtension(window, mode, singularSides);
            return ReferenceEquals(prepared, inner) ? this : new(prepared, Distance);
        }

        var extension = BasisExtension ?? OffsetBasisExtension.Create(Basis, singularSides);
        if (singularSides is { } requested && requested != extension.SingularSides)
            extension = OffsetBasisExtension.Create(Basis, requested, extension.Analytic);
        extension = extension.Prepare(window, mode);
        return ReferenceEquals(extension, BasisExtension) ? this : new(Basis, Distance, extension);
    }

    private ISurface3d SelectBasis(ref double u, ref double v)
    {
        var selected = Basis;
        if (BasisExtension is { } extension)
        {
            var parameter = new Point2d(u, v);
            if (extension.SourceDomain.Contains(parameter))
                return selected;
            selected = extension.Extended ?? Basis;
            if (!extension.ActiveDomain.Contains(parameter))
            {
                var mapped = extension.Map(parameter);
                u = mapped.X;
                v = mapped.Y;
            }
        }

        var domain = selected switch
        {
            BSplineSurface spline => OffsetBasisExtension.Domain(spline),
            HomogeneousBSplineSurface spline => new(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End),
            BallPatchSurface3d ball => OffsetBasisExtension.Domain(ball.Spline),
            _ => Bounds2d.Empty,
        };
        if (domain.IsValid)
        {
            if (double.IsFinite(u))
                u = Math.Clamp(u, domain.Min.X, domain.Max.X);
            if (double.IsFinite(v))
                v = Math.Clamp(v, domain.Min.Y, domain.Max.Y);
        }
        return selected;
    }
}
