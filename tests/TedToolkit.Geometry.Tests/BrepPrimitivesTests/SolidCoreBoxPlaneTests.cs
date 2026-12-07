namespace TedToolkit.Geometry.Tests;

internal sealed class SolidCoreBoxPlaneTests
{
    [Test]
    public async Task Should_retain_the_six_analytic_planes_of_a_rotated_box()
    {
        var expected = (await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE"))["rotated-box"];
        var angle = Math.Atan(.1);
        var origin = new Point3d(2 - 20 * 1.5e-5, 20 - 1.5e-5, 0);
        await Assert.That(Frame3d.TryCreate(origin, new(Math.Cos(angle), Math.Sin(angle), 0),
            new(-Math.Sin(angle), Math.Cos(angle), 0), out var tilted)).IsTrue();

        var box = BrepPrimitives.CreateBox(tilted, 4, 4, 4);

        await Assert.That(box.Faces.ToArray().Count(face => face.Plane is not null)).IsEqualTo((int)expected[0]);
        await Assert.That(box.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(box.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(box.CheckBrep(BrepValidationLevel.Full).IsValid).IsEqualTo(expected[3] > 0);
        await Assert.That(box.GetVolume()).IsEqualTo(expected[4]).Within(1e-9);
        foreach (var face in box.Faces.ToArray())
        {
            var uv = face.Surface.ActiveSurfaceBounds.Midpoint;
            await Assert.That(face.Plane!.Evaluate(uv.X, uv.Y).OffsetFrom(face.Surface.Evaluate(uv.X, uv.Y)).Length)
                .IsLessThanOrEqualTo(1e-12);
        }
    }
}
