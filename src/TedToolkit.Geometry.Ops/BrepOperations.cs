using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Geometric area, effective volume, and region counts of a B-rep record.</summary>
public readonly record struct BrepMeasurements(double SurfaceArea, double Volume, int SolidCount, int VoidCount);

/// <summary>Modeling and query operations on portable B-rep records.</summary>
public static partial class BrepOperations
{
    /// <summary>Measures the body in square and cubic model units and counts its material regions and bounded voids.</summary>
    /// <param name="record">The model to measure.</param>
    /// <param name="relativeTolerance">A finite positive integration tolerance at most one.</param>
    /// <returns>The measurements computed from the reconstructed B-rep.</returns>
    public static BrepMeasurements Measure(BrepRecord record, double relativeTolerance = 1e-6)
    {
        using var call = BrepOperationSession.Begin("measure");
        var body = BrepConverter.ToKernel(record);
        var counts = body.GetMaterialCensus();
        return new(body.GetSurfaceArea(relativeTolerance), body.GetVolume(relativeTolerance), counts.SolidCount, counts.VoidCount);
    }
}
