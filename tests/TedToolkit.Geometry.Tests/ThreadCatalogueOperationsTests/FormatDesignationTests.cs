using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormatDesignationTests
{
    /// <summary>Verifies canonical spelling with the supplied class and hand from the pinned capture.</summary>
    [Test]
    [Arguments("metric-class")]
    [Arguments("typed-case-normalization")]
    [Arguments("empty-class")]
    [Arguments("max-class-bytes")]
    public async Task Should_format_the_canonical_size_with_the_supplied_suffixes(string key)
    {
        var (native, _) = await SolidCoreReference.ReadRecord("thread_catalogue_write", "TEDTOOLKIT_THREAD_CATALOGUE_WRITE_REFERENCE", key);
        var succeeded = ThreadCatalogueOperations.TryFormatDesignation(native.GetProperty("designation").GetString(),
            native.GetProperty("class").GetString(), native.GetProperty("leftHand").GetBoolean(), out var formatted, out _);

        await Assert.That(succeeded).IsTrue();
        await Assert.That(formatted).IsEqualTo(native.GetProperty("written").GetString());
    }

    /// <summary>Verifies the UTF-8 length refusal for a valid designation.</summary>
    [Test]
    public async Task Should_refuse_a_supplied_class_over_the_byte_limit()
    {
        var (native, _) = await SolidCoreReference.ReadRecord("thread_catalogue_write", "TEDTOOLKIT_THREAD_CATALOGUE_WRITE_REFERENCE",
            "unicode-class-over-limit");
        var succeeded = ThreadCatalogueOperations.TryFormatDesignation(native.GetProperty("designation").GetString(),
            native.GetProperty("class").GetString(), native.GetProperty("leftHand").GetBoolean(), out var formatted, out var refusal);

        await Assert.That(succeeded).IsFalse();
        await Assert.That(formatted).IsEqualTo(native.GetProperty("written").GetString());
        await Assert.That(refusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.Refused);
        await Assert.That(refusal.Detail).IsEqualTo("class of that name");
    }

    /// <summary>Verifies that a wrong Unified series is reported before an overlong supplied class.</summary>
    [Test]
    public async Task Should_preserve_the_written_series_refusal_before_checking_the_class_length()
    {
        var succeeded = ThreadCatalogueOperations.TryFormatDesignation("1/4-20 UNF", new string('x', 65), false,
            out var formatted, out var refusal);

        await Assert.That(succeeded).IsFalse();
        await Assert.That(formatted).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.SymbolMismatch);
        await Assert.That(refusal.NamedItem).IsEqualTo((ThreadItemRecord?)ThreadItemRecord.Unf);
        await Assert.That(refusal.FoundDesignation).IsEqualTo("1/4-20 UNC");
    }
}
