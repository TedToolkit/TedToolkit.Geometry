using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <inheritdoc cref="BrepPrimitives.CreatePyramid(Frame3d,double,double)" />
    public static BrepRecord CreatePyramid(Frame3d frame, double length, double height) =>
        BrepConverter.ToRecord(BrepPrimitives.CreatePyramid(frame, length, height));

    /// <inheritdoc cref="BrepPrimitives.CreateSphereWithoutPoles(Frame3d,double,double)" />
    public static BrepRecord CreateSphereWithoutPoles(Frame3d frame, double radius, double tolerance = Brep.DefaultTolerance) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateSphereWithoutPoles(frame, radius, tolerance));

    /// <inheritdoc cref="BrepPrimitives.CreateSphere(Frame3d,double,double,double)" path="/summary | /param | /exception"/>
    /// <returns>The portable spherical sector or sphere.</returns>
    public static BrepRecord CreateSphere(Frame3d frame, double radius, double startAngleDegrees, double endAngleDegrees) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateSphere(frame, radius, startAngleDegrees, endAngleDegrees));

    /// <inheritdoc cref="BrepPrimitives.CreateCone(Frame3d,double,double,double,double,double)" path="/summary | /param | /exception"/>
    /// <returns>The portable conic sector or conic solid.</returns>
    public static BrepRecord CreateCone(Frame3d frame, double baseRadius, double topRadius, double height,
        double startAngleDegrees, double endAngleDegrees) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateCone(frame, baseRadius, topRadius, height, startAngleDegrees, endAngleDegrees));

    /// <inheritdoc cref="BrepPrimitives.CreateCylinder(Frame3d,double,double,double,double)" path="/summary | /param | /exception"/>
    /// <returns>The portable cylindrical sector or cylinder.</returns>
    public static BrepRecord CreateCylinder(Frame3d frame, double radius, double height,
        double startAngleDegrees, double endAngleDegrees) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(frame, radius, height, startAngleDegrees, endAngleDegrees));

    /// <inheritdoc cref="BrepPrimitives.CreateTorus(Frame3d,double,double,double,double)" path="/summary | /param | /exception"/>
    /// <returns>The portable toroidal sector or torus.</returns>
    public static BrepRecord CreateTorus(Frame3d frame, double majorRadius, double minorRadius,
        double startAngleDegrees, double endAngleDegrees) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateTorus(frame, majorRadius, minorRadius, startAngleDegrees, endAngleDegrees));

    /// <inheritdoc cref="BrepPrimitives.CreateCylindricalBox" path="/summary | /param | /exception"/>
    /// <returns>The portable hollow cylindrical sector or tube.</returns>
    public static BrepRecord CreateCylindricalBox(Frame3d frame, double height, double innerRadius, double outerRadius,
        double startAngleDegrees, double endAngleDegrees) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateCylindricalBox(frame, height, innerRadius, outerRadius, startAngleDegrees, endAngleDegrees));

    /// <inheritdoc cref="BrepPrimitives.CreateConeWithEllipticEnds" path="/summary | /param | /remarks | /exception"/>
    /// <returns>The portable tilted-end conic solid or sheet.</returns>
    public static BrepRecord CreateConeWithEllipticEnds(Frame3d frame, double baseRadius, double topRadius, double height,
        Vector2d baseTiltDegrees, Vector2d topTiltDegrees, bool capEnds = true) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateConeWithEllipticEnds(frame, baseRadius, topRadius, height,
            baseTiltDegrees, topTiltDegrees, capEnds));
}
