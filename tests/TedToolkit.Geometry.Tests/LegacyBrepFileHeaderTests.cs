using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBrepFileHeaderTests
{
    [Test]
    [Arguments("current-ascii", true)]
    [Arguments("current-little", true)]
    [Arguments("current-big", true)]
    [Arguments("headerless", false)]
    [Arguments("leading-lf", false)]
    [Arguments("before-healer", false)]
    [Arguments("crlf-signed", false)]
    [Arguments("binary-healer-tag", false)]
    public async Task Should_find_the_version_and_payload_offset_of_a_native_database(string name, bool canonical)
    {
        var sample = (await ReadNative())[name];
        var encoding = (LegacyDatabaseEncoding)(int)sample[0];
        var bytes = sample[5..].Select(value => (byte)value).ToArray();
        var header = LegacyBrepFileHeader.Read(bytes, encoding);
        await Assert.That(header.Version).IsEqualTo((ulong)sample[2]);
        await Assert.That(header.HealerVersion).IsEqualTo((ulong)sample[3]);
        await Assert.That(header.BodyOffset).IsEqualTo((int)sample[4]);
        if (!canonical)
            return;

        var written = LegacyBrepFileHeader.WriteCurrent(encoding);
        await Assert.That(written.AsSpan().SequenceEqual(bytes.AsSpan(0, header.BodyOffset))).IsTrue();
        await Assert.That(LegacyBrepFileHeader.Read(written, encoding)).IsEqualTo(header);
    }

    [Test]
    [Arguments("short-binary-version")]
    [Arguments("short-binary-healer")]
    [Arguments("invalid-ascii-version")]
    [Arguments("missing-ascii-healer")]
    public async Task Should_refuse_the_same_truncated_or_malformed_explicit_headers(string name)
    {
        var sample = (await ReadNative())[name];
        var encoding = (LegacyDatabaseEncoding)(int)sample[0];
        var bytes = sample[2..].Select(value => (byte)value).ToArray();
        await Assert.That(sample[1]).IsEqualTo(0d);
        await Assert.That(() => LegacyBrepFileHeader.Read(bytes, encoding)).Throws<InvalidDataException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("legacy_brep_file_header", "TEDTOOLKIT_LEGACY_BREP_FILE_HEADER_REFERENCE");
}
