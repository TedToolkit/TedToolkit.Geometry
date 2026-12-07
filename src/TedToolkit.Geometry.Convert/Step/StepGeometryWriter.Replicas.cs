// Adapts CARTESIAN_TRANSFORMATION_OPERATOR_3D and CURVE_REPLICA in SolidCore's solidcore-step/src/write.rs. See NOTICE.

using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    /// <summary>Adds a uniform 3D Cartesian transformation operator.</summary>
    /// <param name="transform">A finite affine similarity, including any reflection.</param>
    /// <returns>The CARTESIAN_TRANSFORMATION_OPERATOR_3D instance ID.</returns>
    /// <exception cref="ArgumentException">The transform cannot be expressed as a positive uniform scale and orthogonal axes.</exception>
    public ulong AddTransformation(Transform3d transform) => AddTransformation(DecomposeOperator(transform, null));

    /// <summary>Adds a transformed copy of a curve in the parent's parameter domain.</summary>
    /// <param name="parent">The source curve in local coordinates.</param>
    /// <param name="transform">A finite affine similarity mapping the parent into the exchange's coordinates.</param>
    /// <returns>The CURVE_REPLICA instance ID.</returns>
    /// <exception cref="ArgumentNullException">The parent is null.</exception>
    /// <exception cref="ArgumentException">The parent data or transform is invalid.</exception>
    /// <exception cref="NotSupportedException">The parent has no supported STEP representation.</exception>
    public ulong AddCurveReplica(ICurve3d parent, Transform3d transform) => AddCurveReplica(parent, transform, 0, null);

    private ulong AddCurveReplica(ICurve3d parent, Transform3d transform, int depth, double? authoredScale)
    {
        ArgumentNullException.ThrowIfNull(parent);
        var definition = DecomposeOperator(transform, authoredScale);
        var basis = AddCurve(parent, depth + 1);
        return _writer.AddShared("CURVE_REPLICA", Unnamed, new Reference(basis), new Reference(AddTransformation(definition)));
    }

    private ulong AddTransformation(CartesianOperator definition)
    {
        var x = AddDirection(definition.X);
        var y = AddDirection(definition.Y);
        var z = AddDirection(definition.Z);
        var origin = AddPoint(definition.Origin);
        return _writer.AddShared("CARTESIAN_TRANSFORMATION_OPERATOR_3D", Unnamed, Unnamed,
            new Reference(x), new Reference(y), new Reference(origin), new Real(definition.Scale), new Reference(z));
    }

    private static CartesianOperator DecomposeOperator(Transform3d transform, double? authoredScale)
    {
        const double tolerance = 1e-12;
        Span<double> matrix = stackalloc double[16];
        transform.CopyRowVectorMatrixTo(matrix);
        var scale = authoredScale ?? transform.XAxis.Length;
        if (!(scale > 0 && double.IsFinite(scale)) || !transform.Origin.IsFinite ||
            matrix[3] != 0 || matrix[7] != 0 || matrix[11] != 0 || matrix[15] != 1 ||
            !IsUnitLength(transform.XAxis) || !IsUnitLength(transform.YAxis) || !IsUnitLength(transform.ZAxis))
            throw InvalidOperator();

        var x = transform.XAxis.Divide(scale);
        var y = transform.YAxis.Divide(scale);
        var z = transform.ZAxis.Divide(scale);
        if (!(Math.Abs(x.Dot(y)) <= tolerance && Math.Abs(x.Dot(z)) <= tolerance && Math.Abs(y.Dot(z)) <= tolerance))
            throw InvalidOperator();
        return new(transform.Origin, x, y, z, scale);

        bool IsUnitLength(Vector3d axis) => Math.Abs(axis.Length / scale - 1) <= tolerance;
        static ArgumentException InvalidOperator() =>
            new("A STEP transformation operator requires a finite affine similarity with orthogonal axes.", nameof(transform));
    }

    private readonly record struct CartesianOperator(Point3d Origin, Vector3d X, Vector3d Y, Vector3d Z, double Scale);
}
