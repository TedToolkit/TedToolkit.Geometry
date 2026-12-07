namespace TedToolkit.Geometry.Tests;

internal static class ExactVolumeSplineFixture
{
    internal static (VolumeMap3d Volume, VolumeInputSpace Space) Map(string name) => name switch
    {
        "affine" => (new AffineVolume(new(new(2, -1, .5), new(1.5, .2, -.1), new(.45, 2, .25), new(.1, 0, .75))),
            VolumeInputSpace.Parameters),
        "tilted" => (new TwistVolume(TiltedFrame, 6), VolumeInputSpace.Model),
        "bend" => (new BendVolume(Frame3d.Identity, 2.5, 1e-4), VolumeInputSpace.Parameters),
        "unbend" => (new UnbendVolume(Frame3d.Identity, 2.5, 1e-4), VolumeInputSpace.Parameters),
        "chain" => (new AffineVolume(new(new(2, -1, .5), new(0, 1, 0), new(-1, 0, 0), new(0, 0, 1)))
            .Then(new TwistVolume(Frame3d.Identity, 6)), VolumeInputSpace.Parameters),
        _ => (new TwistVolume(Frame3d.Identity, 6), VolumeInputSpace.Parameters),
    };

    internal static Point3d CurveControl(string name, int i)
    {
        var x = 1.5 + .7 * i;
        var y = .2 + .23 * i * i;
        return name switch
        {
            "tilted" => TiltedFrame.ToWorld(new Point3d(x, y, 1.25)),
            "bend" => new(x, .5, 1.25),
            "unbend" => new(x, .5 * x, 1.25),
            "nonlinear" => new(x, y, i == 1 ? 1.25 + 1e-8 : 1.25),
            _ => new(x, y, 1.25),
        };
    }

    internal static Point3d SurfaceControl(string name, int i, int j)
    {
        var x = 1.5 + .7 * i + .08 * j;
        var y = .2 + .23 * j * j + .04 * i * j;
        var z = 1.25 + .5 * j + .03 * i * j;
        return name switch
        {
            "tilted" => TiltedFrame.ToWorld(new Point3d(x, y, 1.25)),
            "bend" => new(x, .5, z),
            "unbend" => new(x, .5 * x, z),
            "affine" => new(x, y, z),
            _ => new(x, y, 1.25),
        };
    }

    private static Frame3d TiltedFrame
    {
        get
        {
            _ = Frame3d.TryCreate(new(3, -2, 1.5), new(1, 0, 0), new(0, .8, -.6), out var frame);
            return frame;
        }
    }
}
