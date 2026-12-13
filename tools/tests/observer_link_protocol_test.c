#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*
 * Observer Link V3 codec contract test.
 *
 * API assumptions intentionally frozen by this test:
 * - production header: observerLinkProtocol.h
 * - source-neutral prefix: observerLink/OBSERVER_LINK_
 * - shared config type remains observerLinkSharedConfig and carries sourceId
 * - control status exposes independent uint8_t desiredTarget/ownerTarget
 * - planning snapshots/fragments accept source 3 and source 4
 *
 * The test is expected not to compile until S1 provides that production API.
 */
#include "paramSyncMailbox.h"
#include "observerLinkProtocol.h"

typedef struct
{
    uint8_t role;
    uint8_t source;
} observerIdentityCase;

typedef struct
{
    uint8_t desired;
    uint8_t owner;
} kvmRouteCase;

static const observerIdentityCase identityCases[] = {
    { OBSERVER_LINK_ROLE_CORE3, OBSERVER_LINK_SOURCE_CORE3 },
    { OBSERVER_LINK_ROLE_CORE4, OBSERVER_LINK_SOURCE_CORE4 },
};

static const kvmRouteCase kvmRouteCases[] = {
    { OBSERVER_LINK_KVM_TARGET_CORE4, OBSERVER_LINK_KVM_TARGET_NONE },
    { OBSERVER_LINK_KVM_TARGET_CORE3, OBSERVER_LINK_KVM_TARGET_CORE4 },
    { OBSERVER_LINK_KVM_TARGET_CORE0, OBSERVER_LINK_KVM_TARGET_CORE1 },
    { OBSERVER_LINK_KVM_TARGET_CORE1, OBSERVER_LINK_KVM_TARGET_NONE },
};

static uint8_t feedWire(observerLinkParser *parser,
    const uint8_t *wire,
    uint16_t length,
    observerLinkFrame *frame)
{
    uint16_t i;
    uint8_t completed = 0u;

    for (i = 0u; i < length; i++)
    {
        completed = observerLinkParserFeed(parser, wire[i], frame);
    }
    return completed;
}

static observerLinkFrame helloFrame(uint8_t role)
{
    observerLinkFrame frame;
    uint16_t payloadLength = 0u;

    memset(&frame, 0, sizeof(frame));
    frame.major = OBSERVER_LINK_PROTOCOL_MAJOR;
    frame.minor = OBSERVER_LINK_PROTOCOL_MINOR;
    frame.type = OBSERVER_LINK_MSG_HELLO;
    frame.bootSession = 0x12345678u;
    frame.packetSeq = 0x10203040u;
    frame.tickMs = 0x50607080u;
    assert(observerLinkEncodeHello(role,
        OBSERVER_LINK_CAP_CONFIG_STAGING |
        OBSERVER_LINK_CAP_CONFIG_APPLY |
        OBSERVER_LINK_CAP_PLANNING_TRACKS,
        frame.payload,
        &payloadLength) == 1u);
    frame.payloadLength = payloadLength;
    return frame;
}

static void testVersionContract(void)
{
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;
    uint8_t role = 0u;
    uint32_t capabilities = 0u;

    assert(OBSERVER_LINK_PROTOCOL_MAJOR == 3u);
    assert(OBSERVER_LINK_PROTOCOL_MINOR == 2u);
    assert(OBSERVER_LINK_KVM_TARGET_NONE == 0xFFu);

    assert(observerLinkEncodeHello(OBSERVER_LINK_ROLE_CORE3,
        OBSERVER_LINK_CAP_CONFIG_STAGING, payload, &length) == 1u);
    assert(length == 8u);
    assert(payload[1] == 3u);
    assert(payload[2] == 2u);

    payload[1] = 1u;
    assert(observerLinkDecodeHello(payload, length, &role, &capabilities) == 0u);
}

static void testIdentityTable(void)
{
    size_t i;

    for (i = 0u; i < sizeof(identityCases) / sizeof(identityCases[0]); i++)
    {
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;
        uint8_t decodedRole = 0u;
        uint32_t decodedCapabilities = 0u;
        const uint32_t capabilities = OBSERVER_LINK_CAP_CONFIG_STAGING |
            OBSERVER_LINK_CAP_CONFIG_APPLY |
            OBSERVER_LINK_CAP_PLANNING_TRACKS;

        assert(observerLinkEncodeHello(identityCases[i].role,
            capabilities, payload, &length) == 1u);
        assert(observerLinkDecodeHello(payload, length,
            &decodedRole, &decodedCapabilities) == 1u);
        assert(decodedRole == identityCases[i].role);
        assert(decodedCapabilities == capabilities);
    }
}

static void testFrameRoundTrip(void)
{
    observerLinkFrame input = helloFrame(OBSERVER_LINK_ROLE_CORE4);
    observerLinkFrame output;
    observerLinkParser parser;
    uint8_t wire[OBSERVER_LINK_MAX_FRAME_BYTES];
    uint16_t wireLength;

    wireLength = observerLinkEncodeFrame(&input, wire, sizeof(wire));
    assert(wireLength == OBSERVER_LINK_HEADER_BYTES + input.payloadLength +
        OBSERVER_LINK_CRC_BYTES);
    assert(wire[0] == OBSERVER_LINK_SOF0);
    assert(wire[1] == OBSERVER_LINK_SOF1);
    assert(wire[2] == 3u);
    assert(wire[3] == 2u);
    assert(wire[4] == OBSERVER_LINK_MSG_HELLO);
    assert(wire[6] == (uint8_t) input.payloadLength);
    assert(wire[7] == (uint8_t) (input.payloadLength >> 8u));

    memset(&output, 0, sizeof(output));
    observerLinkParserInit(&parser);
    assert(feedWire(&parser, wire, wireLength, &output) == 1u);
    assert(output.major == input.major);
    assert(output.minor == input.minor);
    assert(output.type == input.type);
    assert(output.payloadLength == input.payloadLength);
    assert(output.bootSession == input.bootSession);
    assert(output.packetSeq == input.packetSeq);
    assert(output.tickMs == input.tickMs);
    assert(memcmp(output.payload, input.payload, input.payloadLength) == 0);
}

static void testCrcAndLengthRejection(void)
{
    observerLinkFrame input = helloFrame(OBSERVER_LINK_ROLE_CORE3);
    observerLinkFrame output;
    observerLinkParser parser;
    uint8_t wire[OBSERVER_LINK_MAX_FRAME_BYTES];
    uint16_t wireLength;
    uint16_t invalidLength = (uint16_t) (OBSERVER_LINK_MAX_PAYLOAD_BYTES + 1u);

    wireLength = observerLinkEncodeFrame(&input, wire, sizeof(wire));
    assert(wireLength != 0u);

    observerLinkParserInit(&parser);
    wire[OBSERVER_LINK_HEADER_BYTES] ^= 0x40u;
    assert(feedWire(&parser, wire, wireLength, &output) == 0u);
    assert(parser.crcErrors == 1u);

    wireLength = observerLinkEncodeFrame(&input, wire, sizeof(wire));
    observerLinkParserInit(&parser);
    wire[6] = (uint8_t) invalidLength;
    wire[7] = (uint8_t) (invalidLength >> 8u);
    assert(feedWire(&parser, wire, wireLength, &output) == 0u);
    assert(parser.lengthErrors != 0u);
}

static observerLinkControlStatus safeControlStatus(uint8_t desired,
    uint8_t owner)
{
    observerLinkControlStatus status;

    memset(&status, 0, sizeof(status));
    status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_SAFE;
    status.desiredTarget = desired;
    status.ownerTarget = owner;
    return status;
}

static void testIndependentKvmTargets(void)
{
    static const uint8_t validNavStates[] = { 0u, 2u, 3u, 4u };
    size_t i;

    for (i = 0u; i < sizeof(validNavStates) / sizeof(validNavStates[0]); i++)
    {
        observerLinkControlStatus status = safeControlStatus(
            OBSERVER_LINK_KVM_TARGET_NONE, OBSERVER_LINK_KVM_TARGET_NONE);
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;
        status.navState = validNavStates[i];
        if (status.navState != 0u)
        {
            status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_RUN;
            status.flags = OBSERVER_LINK_CONTROL_FLAG_STATUS_VALID |
                OBSERVER_LINK_CONTROL_FLAG_REQUIRED_VISION;
        }
        if (status.navState == 2u)
        {
            status.activeSource = OBSERVER_LINK_SOURCE_CORE1;
            status.controlClass = OBSERVER_LINK_CONTROL_CLASS_CORE1_TRACK;
        }
        else if (status.navState == 4u)
        {
            status.controlClass = OBSERVER_LINK_CONTROL_CLASS_SEARCH;
        }
        assert(observerLinkEncodeControlStatus(&status, payload, &length) == 1u);
    }
    {
        observerLinkControlStatus status = safeControlStatus(
            OBSERVER_LINK_KVM_TARGET_NONE, OBSERVER_LINK_KVM_TARGET_NONE);
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;
        status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_RUN;
        status.flags = OBSERVER_LINK_CONTROL_FLAG_STATUS_VALID |
            OBSERVER_LINK_CONTROL_FLAG_REQUIRED_VISION;
        status.navState = 1u;
        assert(observerLinkEncodeControlStatus(&status, payload, &length) == 0u);
    }

    for (i = 0u; i < sizeof(kvmRouteCases) / sizeof(kvmRouteCases[0]); i++)
    {
        observerLinkControlStatus input = safeControlStatus(
            kvmRouteCases[i].desired, kvmRouteCases[i].owner);
        observerLinkControlStatus output;
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;

        assert(observerLinkEncodeControlStatus(&input, payload, &length) == 1u);
        assert(length == OBSERVER_LINK_CORE1_HEARTBEAT_BYTES);
        assert(length == 25u);
        assert(observerLinkDecodeControlStatus(payload, length, &output) == 1u);
        assert(output.desiredTarget == kvmRouteCases[i].desired);
        assert(output.ownerTarget == kvmRouteCases[i].owner);
    }

    {
        observerLinkKvmControl input;
        observerLinkKvmControl output;
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;

        memset(&input, 0, sizeof(input));
        input.targetSession = 11u;
        input.routeSession = 12u;
        input.routeEpoch = 13u;
        input.leaseMs = 1000u;
        input.target = OBSERVER_LINK_KVM_TARGET_CORE4;
        assert(observerLinkEncodeKvmControl(&input, payload, &length) == 1u);
        assert(observerLinkDecodeKvmControl(payload, length, &output) == 1u);
        assert(output.target == OBSERVER_LINK_KVM_TARGET_CORE4);
        assert(output.targetSession == input.targetSession);
        assert(output.routeSession == input.routeSession);
        assert(output.routeEpoch == input.routeEpoch);
    }
}

static observerLinkSharedConfig baseConfig(uint8_t source)
{
    observerLinkSharedConfig config;

    memset(&config, 0, sizeof(config));
    config.revision = 7u;
    config.sourceId = source;
    config.profileVersion = 1u;
    config.detectMode = 0u;
    config.maxBeacons = 1u;
    config.hash = observerLinkSharedConfigHash(&config);
    return config;
}

static void testConfigAndAckTable(void)
{
    size_t i;

    for (i = 0u; i < sizeof(identityCases) / sizeof(identityCases[0]); i++)
    {
        observerLinkSharedConfig input = baseConfig(identityCases[i].source);
        observerLinkSharedConfig output;
        observerLinkConfigAck ack;
        observerLinkConfigAck decodedAck;
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;

        assert(observerLinkEncodeSharedConfig(&input, payload, &length) == 1u);
        assert(observerLinkDecodeSharedConfig(payload, length, &output) == 1u);
        assert(output.sourceId == identityCases[i].source);
        assert(output.revision == input.revision);
        assert(output.hash == input.hash);
        assert(observerLinkSharedConfigHash(&output) == input.hash);

        memset(&ack, 0, sizeof(ack));
        ack.ownerSession = 0xA5000000u | identityCases[i].source;
        ack.revision = input.revision;
        ack.hash = input.hash;
        ack.desiredMode = input.detectMode;
        ack.appliedMode = input.detectMode;
        ack.status = OBSERVER_LINK_CONFIG_APPLIED;
        ack.reason = OBSERVER_LINK_REJECT_NONE;
        length = 0u;
        assert(observerLinkEncodeConfigAck(&ack, payload, &length) == 1u);
        assert(observerLinkDecodeConfigAck(payload, length, &decodedAck) == 1u);
        assert(memcmp(&decodedAck, &ack, sizeof(ack)) == 0);
    }
}

static void testPlanningFragmentSources(void)
{
    size_t i;

    for (i = 0u; i < sizeof(identityCases) / sizeof(identityCases[0]); i++)
    {
        observerLinkPlanningTrackSnapshot snapshot;
        observerLinkPlanningTrackFragment fragment;
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;

        memset(&snapshot, 0, sizeof(snapshot));
        snapshot.valid = 1u;
        snapshot.sourceId = identityCases[i].source;
        snapshot.ownerSession = 0xB5000000u | identityCases[i].source;
        snapshot.revision = 9u;
        snapshot.hash = 0x10203040u + identityCases[i].source;
        snapshot.appFrameSeq = 10u;
        snapshot.captureTickMs = 20u;
        snapshot.trackerFrameSeq = 30u;
        snapshot.retainedCount = 0u;

        assert(observerLinkEncodePlanningTrackFragment(
            &snapshot, 0u, payload, &length) == 1u);
        assert(observerLinkDecodePlanningTrackFragment(
            payload, length, &fragment) == 1u);
        assert(fragment.sourceId == identityCases[i].source);
        assert(fragment.ownerSession == snapshot.ownerSession);
        assert(fragment.revision == snapshot.revision);
        assert(fragment.hash == snapshot.hash);
    }
}

static void testPlanningBorderRejectedFlag(void)
{
    observerLinkPlanningTrackSnapshot snapshot;
    observerLinkPlanningTrackFragment fragment;
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;

    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.valid = 1u;
    snapshot.sourceId = OBSERVER_LINK_SOURCE_CORE3;
    snapshot.ownerSession = 7u;
    snapshot.revision = 8u;
    snapshot.hash = 9u;
    snapshot.appFrameSeq = 10u;
    snapshot.captureTickMs = 11u;
    snapshot.trackerFrameSeq = 12u;
    snapshot.confirmedTotal = 1u;
    snapshot.freshTotal = 1u;
    snapshot.freshLeft = 1u;
    snapshot.retainedCount = 2u;
    snapshot.tracks[0].trackId = 41u;
    snapshot.tracks[0].flags = OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
    snapshot.tracks[1].centerX = 40u;
    snapshot.tracks[1].centerY = 50u;
    snapshot.tracks[1].predX = 41u;
    snapshot.tracks[1].predY = 51u;
    snapshot.tracks[1].size = 100u;
    snapshot.tracks[1].predSize = 101u;
    snapshot.tracks[1].trackId = 42u;
    snapshot.tracks[1].flags = OBSERVER_LINK_TRACK_FLAG_FRESH;

    assert(observerLinkEncodePlanningTrackFragment(
        &snapshot, 0u, payload, &length) == 1u);
    assert((payload[OBSERVER_LINK_PLANNING_TRACK_FRAGMENT_HEADER_BYTES + 11u] &
        0x10u) != 0u);
    assert(observerLinkDecodePlanningTrackFragment(
        payload, length, &fragment) == 1u);
    assert(fragment.tracks[0].flags ==
        OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED);
    assert(fragment.confirmedTotal == 1u);
    assert(fragment.retainedCount == 2u);

    payload[OBSERVER_LINK_PLANNING_TRACK_FRAGMENT_HEADER_BYTES + 11u] |= 0x20u;
    assert(observerLinkDecodePlanningTrackFragment(
        payload, length, &fragment) == 0u);

    snapshot.tracks[0].centerX = 1u;
    assert(observerLinkEncodePlanningTrackFragment(
        &snapshot, 0u, payload, &length) == 0u);
    snapshot.tracks[0].centerX = 0u;
    snapshot.tracks[0].flags |= OBSERVER_LINK_TRACK_FLAG_FRESH;
    assert(observerLinkEncodePlanningTrackFragment(
        &snapshot, 0u, payload, &length) == 0u);
    snapshot.tracks[0].flags = OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
    snapshot.confirmedTotal = 0u;
    assert(observerLinkEncodePlanningTrackFragment(
        &snapshot, 0u, payload, &length) == 0u);
}

static void testHealthSources(void)
{
    size_t i;

    for (i = 0u; i < sizeof(identityCases) / sizeof(identityCases[0]); i++)
    {
        observerLinkHealth input;
        observerLinkHealth output;
        uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
        uint16_t length = 0u;

        memset(&input, 0, sizeof(input));
        input.ownerSession = 0xC5000000u | identityCases[i].source;
        input.appFrameSeq = 101u + identityCases[i].source;
        input.captureTickMs = 202u + identityCases[i].source;
        input.bridgeSeq = 303u + identityCases[i].source;
        input.frameAgeMs = 20u;
        input.bridgeAgeMs = 30u;
        input.sourceId = identityCases[i].source;
        input.cameraState = 1u;
        input.configState = OBSERVER_LINK_CONFIG_APPLIED;
        input.flags = 0x05u;

        assert(observerLinkEncodeHealth(&input, payload, &length) == 1u);
        assert(length == OBSERVER_LINK_HEALTH_BYTES);
        assert(length == 24u);
        assert(observerLinkDecodeHealth(payload, length, &output) == 1u);
        assert(memcmp(&output, &input, sizeof(input)) == 0);
    }
}

static void testSequenceMonotonicity(void)
{
    uint32_t current = 1u;
    uint32_t next;
    for (next = 2u; next <= 7u; ++next)
    {
        assert(observerLinkSequenceIsNewer(next, current) == 1u);
        current = next;
    }
    assert(observerLinkSequenceIsNewer(1u, current) == 0u);
    assert(observerLinkSequenceIsNewer(UINT32_MAX, current) == 0u);
    assert(observerLinkSequenceIsNewer(1u, UINT32_MAX) == 1u);
    assert(observerLinkSequenceIsNewer(0u, UINT32_MAX) == 0u);
    assert(observerLinkSequenceIsNewer(0x80000001u, 1u) == 0u);
}

static void testRxSessionFence(void)
{
    assert(observerLinkRxSessionClassify(0u, 9u, 77u, 1u,
        1u, 1u, 0u) == OBSERVER_LINK_RX_SESSION_REJECT);
    assert(observerLinkRxSessionClassify(0u, 9u, 77u, 1u,
        1u, 1u, 1u) == OBSERVER_LINK_RX_SESSION_REBIND);
    assert(observerLinkRxSessionClassify(0u, 9u, 77u, 1u,
        9u, 1u, 1u) == OBSERVER_LINK_RX_SESSION_REBIND);
    assert(observerLinkRxSessionClassify(1u, 9u, 77u, 1u,
        10u, 1u, 1u) == OBSERVER_LINK_RX_SESSION_REJECT);
    assert(observerLinkRxSessionClassify(1u, 9u, 77u, 1u,
        9u, 77u, 0u) == OBSERVER_LINK_RX_SESSION_REJECT);
    assert(observerLinkRxSessionClassify(1u, 9u, 77u, 1u,
        9u, 78u, 0u) == OBSERVER_LINK_RX_SESSION_ACCEPT);
    assert(observerLinkRxSessionClassify(1u, 9u, UINT32_MAX, 1u,
        9u, 1u, 0u) == OBSERVER_LINK_RX_SESSION_ACCEPT);
    assert(observerLinkRxSessionClassify(0u, 0u, 0u, 0u,
        0u, 1u, 1u) == OBSERVER_LINK_RX_SESSION_REJECT);
    assert(observerLinkRxSessionClassify(0u, 0u, 0u, 0u,
        1u, 0u, 1u) == OBSERVER_LINK_RX_SESSION_REJECT);
}

static void testParamFrameCarriesPayloadCrc(void)
{
    observerParamFrame input;
    observerParamFrame output;
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;
    uint8_t i;

    memset(&input, 0, sizeof(input));
    input.transactionId = 0x12345678u;
    input.payloadCrc32 = 0x89ABCDEFu;
    input.offset = 7u;
    input.totalLength = 99u;
    input.op = PARAM_SYNC_OP_READ_RUNTIME_CHUNK;
    input.slot = 4u;
    input.target = OBSERVER_LINK_SOURCE_CORE3;
    input.status = PARAM_SYNC_STATUS_OK;
    input.length = OBSERVER_PARAM_DATA_BYTES;
    for (i = 0u; i < input.length; i++) input.data[i] = (uint8_t) (i + 1u);

    assert(observerParamEncode(&input, payload, &length) != 0u);
    assert(length == OBSERVER_LINK_MAX_PAYLOAD_BYTES);
    assert(payload[12] == 0xEFu && payload[13] == 0xCDu &&
           payload[14] == 0xABu && payload[15] == 0x89u);
    assert(payload[16] == OBSERVER_PARAM_DATA_BYTES);
    assert(observerParamDecode(payload, length, &output) != 0u);
    assert(output.transactionId == input.transactionId);
    assert(output.payloadCrc32 == input.payloadCrc32);
    assert(output.offset == input.offset &&
           output.totalLength == input.totalLength);
    assert(output.length == input.length &&
           memcmp(output.data, input.data, input.length) == 0);

    payload[16]++;
    assert(observerParamDecode(payload, length, &output) == 0u);
}

int main(void)
{
    testVersionContract();
    testIdentityTable();
    testFrameRoundTrip();
    testCrcAndLengthRejection();
    testParamFrameCarriesPayloadCrc();
    testIndependentKvmTargets();
    testConfigAndAckTable();
    testPlanningFragmentSources();
    testPlanningBorderRejectedFlag();
    testHealthSources();
    testSequenceMonotonicity();
    testRxSessionFence();
    puts("observer link protocol V3 codec tests passed");
    return 0;
}
