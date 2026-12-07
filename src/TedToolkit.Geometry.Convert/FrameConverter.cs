using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Maps oriented frames and sketch planes to the shared kernel coordinate frame.</summary>
public static class FrameConverter
{
    /// <summary>Copies a frame's origin and in-plane axes.</summary>
    /// <param name="frame">The kernel coordinate frame.</param>
    /// <returns>The portable frame definition.</returns>
    public static FrameRecord ToRecord(Frame3d frame) => Write(frame);

    /// <summary>Constructs a kernel frame using the stored origin and valid orthonormal axes.</summary>
    /// <param name="record">The origin and two axes in model coordinates.</param>
    /// <returns>The kernel frame.</returns>
    /// <exception cref="ArgumentException">The origin or axes are invalid.</exception>
    public static Frame3d ToKernel(FrameRecord record) => ReadFrame(record);

    /// <summary>Copies a kernel frame as the oriented plane of a sketch.</summary>
    /// <param name="frame">The sketch frame.</param>
    /// <returns>The portable sketch plane.</returns>
    public static SketchPlaneRecord ToSketchPlaneRecord(Frame3d frame) => new(Write(frame.Origin), Write(frame.XAxis), Write(frame.YAxis));

    /// <summary>Constructs a kernel frame from the stored sketch plane.</summary>
    /// <param name="record">The sketch origin and orthonormal axes.</param>
    /// <returns>The kernel frame for the sketch plane.</returns>
    /// <exception cref="ArgumentException">The origin or axes are invalid.</exception>
    public static Frame3d ToKernel(SketchPlaneRecord record) => ReadFrame(new FrameRecord(record.Origin, record.XAxis, record.YAxis));
}
