using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Combines the material of two portable B-reps.</summary>
    /// <param name="first">The first closed manifold or empty body.</param>
    /// <param name="second">The second closed manifold or empty body.</param>
    /// <param name="operation">The material operation.</param>
    /// <param name="tolerance">An optional finite positive intersection tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels the operation.</param>
    /// <returns>The portable result, including an exterior-only record when the result is empty.</returns>
    /// <remarks>Supports separate and transverse boundaries, mixed affine polygon contacts, matching spline
    /// boundaries and cap rims, and complete coaxial bands with matching walls or aligned cylinder and frustum seams.</remarks>
    public static BrepRecord Boolean(BrepRecord first, BrepRecord second, BrepBooleanOperation operation, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        using var call = BrepOperationSession.Begin("boolean", cancellationToken);
        var a = BrepConverter.ToKernel(first, validateTopology: true);
        var b = ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second, validateTopology: true);
        var result = Brep.Boolean(a, b, operation, tolerance, cancellationToken);
        return BrepConverter.ToBooleanResultRecord(result, cancellationToken);
    }
}
