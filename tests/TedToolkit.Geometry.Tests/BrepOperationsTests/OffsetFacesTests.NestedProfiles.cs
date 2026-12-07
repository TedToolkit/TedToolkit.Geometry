using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    /// <summary>Compares nested profile steps, including the missing seam between equally moved regions.</summary>
    [Test]
    [Arguments("ring-up", 2d, 1, "4,8")]
    [Arguments("ring-down", -2d, 1, "4,8")]
    [Arguments("center-up", 2d, 1, "4")]
    [Arguments("center-down", -2d, 1, "4")]
    [Arguments("nested-disk-up", 2d, 2, "8")]
    [Arguments("surround-center-up", 2d, 2, "4,8")]
    [Arguments("nested-surround-down", -2d, 1, "8")]
    [Arguments("three-boundaries", 1.5d, 2, "2,4,8")]
    public async Task Should_match_native_nested_profile_steps(string scenario, double distance, int selectedCount,
        string radiusList)
    {
        var (record, native) = await SolidCoreReference.ReadRecord("nested_profile_face_steps",
            "TEDTOOLKIT_NESTED_PROFILE_FACE_STEPS_REFERENCE", $"{scenario}-stock");
        var stock = BrepConverter.ToKernel(SolidCoreBrepReference.Read(record));
        var selection = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
        {
            var box = stock.GetFaceBounds(id, modelTolerance: 0);
            if (Math.Abs(box.Min.Z - 20) > 1e-8 || Math.Abs(box.Max.Z - 20) > 1e-8)
                return false;
            var width = box.Size.X;
            return scenario switch
            {
                "ring-up" or "ring-down" => Math.Abs(width - 16) < 1e-8,
                "center-up" or "center-down" => width < 10,
                "nested-disk-up" => width < 20,
                "surround-center-up" => width > 30 || width < 10,
                "nested-surround-down" => width > 30,
                _ => Math.Abs(width - 16) < 1e-8 || width < 6,
            };
        }).ToArray();
        await Assert.That(selection.Length).IsEqualTo(selectedCount);
        var expected = native[scenario];
        await Assert.That(expected[0]).IsEqualTo(1d);
        var moved = await Compare(stock, selection, distance, expected, native[$"history-{scenario}"]);
        var radii = radiiFromRims(moved);
        var expectedRadii = radiusList.Split(',').Select(value => double.Parse(value,
            System.Globalization.CultureInfo.InvariantCulture)).ToArray();
        await Assert.That(radii.Length).IsEqualTo(2 * expectedRadii.Length);
        for (var i = 0; i < radii.Length; i++)
            await Assert.That(radii[i]).IsEqualTo(expectedRadii[i / 2]).Within(1e-9);

        static double[] radiiFromRims(Brep body) => body.Edges.ToArray()
            .Where(edge => edge.StartVertex == edge.EndVertex)
            .Select(edge => edge.Curve.Evaluate(edge.Interval.Evaluate(.32)))
            .Select(point => double.Hypot(point.X - 15, point.Y - 14))
            .Order().ToArray();
    }
}
