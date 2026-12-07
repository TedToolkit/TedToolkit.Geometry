using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplitBodyBySheetTests
{
    /// <summary>Verifies that reversing the cutter chart swaps the two parts without changing either input.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_define_the_parts_by_the_sheet_chart(bool reversed)
    {
        var input = SplitBodyTests.MakeInput();
        var tool = BrepPrimitives.CreatePlanarRectangle(SplitBodyTests.MakePlane(3, reversed), new(-1, -1, 11, 11));
        var sheet = BrepConverter.ToRecordWithRadialUses(tool);
        var result = BrepOperations.SplitBodyBySheet(input, sheet, new(0));
        var native = (await CurvatureSampleReference.Read())[reversed ? "split-body-reversed-sheet" : "split-body-sheet"];
        await SplitBodyTests.CheckParts(result, native);
        var parts = result!.Value;
        var negative = BrepConverter.ToKernel(parts.Negative).GetBounds(BrepBoundsMode.Tight);
        var positive = BrepConverter.ToKernel(parts.Positive).GetBounds(BrepBoundsMode.Tight);
        await Assert.That(reversed ? negative.Min.X : negative.Max.X).IsEqualTo(3d).Within(1e-9);
        await Assert.That(reversed ? positive.Max.X : positive.Min.X).IsEqualTo(3d).Within(1e-9);
        await Assert.That(BrepConverter.ToKernel(sheet).Faces.Length).IsEqualTo(1);
    }

    /// <summary>Verifies that a hole inside the cut prevents the sheet from separating the body.</summary>
    [Test]
    public async Task Should_respect_a_hole_in_the_slicing_sheet()
    {
        var plane = SplitBodyTests.MakePlane(3);
        var outside = BrepPrimitives.CreatePlanarRectangle(plane, new(-1, -1, 11, 11));
        var opening = BrepPrimitives.CreatePlanarRectangle(plane, new(4, 4, 6, 6));
        var tool = Brep.BooleanPlanar(outside, opening, PlanarBooleanOperation.Difference);
        var result = BrepOperations.SplitBodyBySheet(SplitBodyTests.MakeInput(), BrepConverter.ToRecordWithRadialUses(tool), new(0));
        await SplitBodyTests.CheckParts(result, (await CurvatureSampleReference.Read())["split-body-holed-sheet"]);
    }
}
