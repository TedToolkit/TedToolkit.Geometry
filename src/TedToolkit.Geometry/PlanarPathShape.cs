using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>One planar shape ready for an external geometry writer.</summary>
public abstract record PlanarPathShape
{
    /// <summary>A line retaining its stored endpoints.</summary>
    public sealed record Line(Point2d Start, Point2d End) : PlanarPathShape;

    /// <summary>A complete circle.</summary>
    public sealed record Circle(ProfileCircle Support) : PlanarPathShape;

    /// <summary>A counterclockwise circular arc with endpoints in degrees modulo one turn.</summary>
    public sealed record Arc(ProfileCircle Support, double StartDegrees, double EndDegrees) : PlanarPathShape;

    /// <summary>An elliptical arc with counterclockwise parameters in radians.</summary>
    public sealed record Ellipse(ProfileEllipseArc Geometry) : PlanarPathShape;

    /// <summary>A clamped spline retaining the original controls and optional weights.</summary>
    public sealed record Spline(int Degree, ImmutableArray<double> Knots, ImmutableArray<Point2d> Controls,
        ImmutableArray<double> Weights) : PlanarPathShape;

    /// <summary>Consecutive straight and bulged edges, carrying a closing flag when their endpoints join.</summary>
    public sealed record Polyline(ImmutableArray<BulgedPathVertex> Vertices, bool Closed) : PlanarPathShape;
}

/// <summary>How admitted planar pieces are represented for export.</summary>
public enum PlanarPathStyle
{
    /// <summary>Preserve exact analytic shapes and the original spline control values.</summary>
    Exact,
    /// <summary>Pack compatible lines and circular arcs into uninterrupted signed-bulge runs.</summary>
    BulgedPolyline,
    /// <summary>Accept lines and circular arcs, including free-form pieces previously fitted by the caller.</summary>
    LinesAndArcs,
}

/// <summary>Describes a target writer's decoded numeric values without changing the original output geometry.</summary>
public sealed class PlanarPathEncoding
{
    /// <summary>Creates an encoding, using full double precision when a callback is omitted.</summary>
    /// <param name="length">Returns the decoded finite coordinate, axis, or radius, or null when unrepresentable.</param>
    /// <param name="dimensionless">Returns the decoded finite angle, bulge, or weight, or null when unrepresentable.</param>
    /// <param name="minimumEllipseRatio">The least minor-to-major ratio supported by the writer.</param>
    /// <param name="turnSnapRadians">The interval below a full turn that the writer treats as zero for ellipse parameters.</param>
    public PlanarPathEncoding(Func<double, double?>? length = null, Func<double, double?>? dimensionless = null,
        double minimumEllipseRatio = 1e-12, double turnSnapRadians = 1e-12)
    {
        Length = length ?? Identity;
        Dimensionless = dimensionless ?? Identity;
        MinimumEllipseRatio = minimumEllipseRatio;
        TurnSnapRadians = turnSnapRadians;
    }

    internal Func<double, double?> Length { get; }
    internal Func<double, double?> Dimensionless { get; }
    internal double MinimumEllipseRatio { get; }
    internal double TurnSnapRadians { get; }
    internal static PlanarPathEncoding Default { get; } = new();
    private static double? Identity(double value) => value;
}

/// <summary>A path export refusal with the original source piece location, when applicable.</summary>
public sealed class PlanarPathExportException : ArgumentException
{
    /// <summary>Creates a refusal, optionally pinpointing an original source piece.</summary>
    public PlanarPathExportException(string message, int? pieceIndex = null, int? pieceCount = null) : base(message) =>
        (PieceIndex, PieceCount) = (pieceIndex, pieceCount);

    /// <summary>Gets the original zero-based source piece index, when applicable.</summary>
    public int? PieceIndex { get; }

    /// <summary>Gets the original number of source pieces, when applicable.</summary>
    public int? PieceCount { get; }
}
