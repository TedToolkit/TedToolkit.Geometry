using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Finds the nearest trimmed face of a portable body for each dogbone pick.</summary>
    /// <param name="body">The portable B-rep snapshot.</param>
    /// <param name="points">Up to 10,000 finite positions in the body's model coordinates.</param>
    /// <param name="reach">The finite nonnegative picking distance in model units. A face exactly at this distance can be picked.</param>
    /// <param name="cancellationToken">Cancels before conversion or during the face searches.</param>
    /// <returns>One face ID or null per input point. Equally near faces are resolved in record order.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">A position is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reach or number of picks is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BrepFaceId?[] PickDogboneFaces(BrepRecord body, ReadOnlySpan<Coordinate3> points, double reach,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(points.Length, 10_000, nameof(points));
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        cancellationToken.ThrowIfCancellationRequested();

        var positions = new Point3d[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var point = CoordinateConversion.Read(points[i]);
            if (!point.IsFinite)
                throw new ArgumentException("Every pick must be finite.", nameof(points));
            positions[i] = point;
        }
        return BrepConverter.ToKernel(body).PickDogboneFaces(positions, reach, cancellationToken);
    }

    /// <summary>Plans cylindrical cutters for selected corners on a portable body.</summary>
    /// <param name="body">The portable B-rep snapshot.</param>
    /// <param name="options">The cutter settings and optional direction filter for explicitly selected edges.</param>
    /// <param name="edges">Selected edge IDs in record order.</param>
    /// <param name="faces">Selected face IDs in record order.</param>
    /// <param name="cancellationToken">Cancels conversion and planning.</param>
    /// <returns>The cutters and reasons why any selection was skipped.</returns>
    public static DogbonePlan PlanDogboneReliefs(BrepRecord body, DogboneBodyOptions options,
        ReadOnlySpan<BrepEdgeId> edges = default, ReadOnlySpan<BrepFaceId> faces = default,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(body).PlanDogboneReliefs(options, edges, faces, cancellationToken);

    /// <summary>Plans and subtracts cylindrical cutters for selected corners on a portable body.</summary>
    /// <param name="body">The portable B-rep snapshot.</param>
    /// <param name="options">The cutter settings and optional direction filter for explicitly selected edges.</param>
    /// <param name="plan">The selected cutters and skipped selections.</param>
    /// <param name="edges">Selected edge IDs in record order.</param>
    /// <param name="faces">Selected face IDs in record order.</param>
    /// <param name="cancellationToken">Cancels conversion, planning and cutting.</param>
    /// <returns>The resulting portable solid.</returns>
    public static BrepRecord CutDogboneReliefs(BrepRecord body, DogboneBodyOptions options, out DogbonePlan plan,
        ReadOnlySpan<BrepEdgeId> edges = default, ReadOnlySpan<BrepFaceId> faces = default,
        CancellationToken cancellationToken = default)
    {
        var source = BrepConverter.ToKernel(body);
        plan = source.PlanDogboneReliefs(options, edges, faces, cancellationToken);
        return BrepConverter.ToRecord(source.ApplyDogboneReliefs(plan, cancellationToken));
    }
}
