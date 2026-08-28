/// Decode-equality checker for the G-code decoding experiment.
///
/// Streams every given file through the firmware's own reader stack
/// (character by character via stream_getc, mirroring how the media
/// prefetch's fetch_command consumes the reader) and asserts that all
/// files deliver the identical sequence of commands.
///
/// Normalization applied while comparing, matching fetch_command's
/// behavior: full-line comments are skipped (the plain file carries the
/// mandatory producer line; bgcode variants do not) and empty lines are
/// skipped (MeatPack-encoded files deliver an extra empty line after
/// odd-length G lines - a verified encoder artifact).
///
/// Runs as a Catch2 test (the test stubs require a Catch2 context).
/// File list comes from environment variables:
///   DECODE_EQ_REFERENCE=/path/to/canonical.gcode
///   DECODE_EQ_VARIANTS=/path/a.bgcode:/path/b.bgcode:...
///
/// Example:
///   DECODE_EQ_REFERENCE=.../hemisphere.canonical.gcode \
///   DECODE_EQ_VARIANTS=.../hemisphere_M0_H0.bgcode:.../hemisphere_M1_H1.bgcode \
///   ./decode_equality "[decode_equality]"

#include <gcode_reader_any.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

struct StreamResult {
    std::vector<std::string> commands;
    size_t skipped_comments = 0;
    size_t skipped_empty = 0;
};

StreamResult stream_all(const std::string &path) {
    StreamResult res;
    AnyGcodeFormatReader reader(path.c_str());
    REQUIRE(reader.is_open());
    // Needed for encrypted files: performs the initial asymmetric
    // decryption (identity + key block processing), same as the
    // encrypted-file cases in gcode_reader.cpp. Harmless for plain files.
    REQUIRE(reader->valid_for_print(true));
    REQUIRE(reader->stream_gcode_start(0) == IGcodeReader::Result_t::RESULT_OK);

    std::string line;
    IGcodeReader::Result_t r;
    char c;
    while ((r = reader->stream_getc(c)) == IGcodeReader::Result_t::RESULT_OK) {
        if (c != '\n') {
            line.push_back(c);
            continue;
        }
        if (line.empty()) {
            res.skipped_empty++;
        } else if (line[0] == ';') {
            res.skipped_comments++;
        } else {
            res.commands.push_back(line);
        }
        line.clear();
    }
    REQUIRE(r == IGcodeReader::Result_t::RESULT_EOF);
    if (!line.empty()) { // last line without trailing newline
        if (line[0] == ';') {
            res.skipped_comments++;
        } else {
            res.commands.push_back(line);
        }
    }
    return res;
}

std::vector<std::string> split(const char *value, char sep) {
    std::vector<std::string> out;
    std::string cur;
    for (const char *p = value; *p; ++p) {
        if (*p == sep) {
            if (!cur.empty()) {
                out.push_back(cur);
            }
            cur.clear();
        } else {
            cur.push_back(*p);
        }
    }
    if (!cur.empty()) {
        out.push_back(cur);
    }
    return out;
}

} // namespace

TEST_CASE("decode equality across variants", "[decode_equality]") {
    const char *ref_path = std::getenv("DECODE_EQ_REFERENCE");
    const char *variants_env = std::getenv("DECODE_EQ_VARIANTS");
    if (ref_path == nullptr || variants_env == nullptr) {
        SKIP("DECODE_EQ_REFERENCE / DECODE_EQ_VARIANTS not set");
    }

    printf("reference: %s\n", ref_path);
    const StreamResult ref = stream_all(ref_path);
    printf("  commands=%zu skipped_comments=%zu skipped_empty=%zu\n",
        ref.commands.size(), ref.skipped_comments, ref.skipped_empty);
    REQUIRE(ref.commands.size() > 0);

    for (const std::string &path : split(variants_env, ':')) {
        INFO("variant: " << path);
        const StreamResult v = stream_all(path);
        printf("checking %s: commands=%zu skipped_comments=%zu skipped_empty=%zu\n",
            path.c_str(), v.commands.size(), v.skipped_comments, v.skipped_empty);

        REQUIRE(v.commands.size() == ref.commands.size());
        for (size_t k = 0; k < v.commands.size(); ++k) {
            if (v.commands[k] != ref.commands[k]) {
                INFO("first divergence at command " << k);
                INFO("ref: " << ref.commands[k]);
                INFO("got: " << v.commands[k]);
                REQUIRE(v.commands[k] == ref.commands[k]);
            }
        }
        printf("  OK, identical command sequence\n");
    }
}
