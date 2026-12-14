using SPECULAPipeWireHIL
using AdaptiveOpticsSim.AlgorithmGraphs:
    adopt_hil_command!, hil_boundary_status, hil_command_buffer, hil_frame_buffer,
    reset_hil_boundary!, step_hil_frame!
using AdaptiveOpticsSimPipeWireHIL: frame_acquisition_generation
import AdaptiveOpticsSimPipeWireHIL
using Aqua
using PipeWireAO
using PipeWireAO_jll
using PythonCall
using Test

const Adapter = SPECULAPipeWireHIL
const FIXTURE = let sys = pyimport("sys")
    sys.path.insert(0, @__DIR__)
    try
        pyimport("plant").Plant
    finally
        sys.path.pop(0)
    end
end

const FRAME_SCHEMA = "test/specula-camera/1"
const COMMAND_SCHEMA = "pipewireao/dm-command-opd-um-f32/1"

function wire(; adc=true)
    return Dict{String,Any}(
        "camera" => "wfs", "mirror" => "primary",
        "frame_node_name" => "specula-wfs", "command_node_name" => "specula-primary",
        "frame_shape" => (adc ? [3, 3] : [2, 3]), "frame_encoding" => (adc ? "uint16" : "float32"),
        "frame_schema" => FRAME_SCHEMA, "command_schema" => COMMAND_SCHEMA,
        "command_count" => 2, "command_scale" => 1.0f0, "rate" => [500, 1],
        "exposure_duration_ns" => 2_000_000, "timeout_ns" => 5_000_000_000,
    )
end

function named_wire()
    document = wire()
    document["commands"] = [
        Dict("mirror" => "primary", "node_name" => "specula-primary",
            "schema" => COMMAND_SCHEMA, "count" => 2, "scale" => 2.0f0),
        Dict("mirror" => "secondary", "node_name" => "specula-secondary",
            "schema" => COMMAND_SCHEMA, "count" => 1, "scale" => 0.5f0),
    ]
    return document
end

@testset "Package quality" begin
    Aqua.test_all(Adapter)
end

lockstep(plant=FIXTURE()) = first(Adapter.prepare_boundary(plant, wire(), "/test-core"))

@testset "Shared HIL entry point" begin
    @test Adapter.prepare_pipewire_hil === AdaptiveOpticsSimPipeWireHIL.prepare_pipewire_hil
end

@testset "Initial ADC camera buffer" begin
    plant = FIXTURE()
    boundary, cfg = Adapter.prepare_boundary(plant, wire(), "/test-core")
    @test cfg isa PipeWireHILConfiguration
    @test size(hil_frame_buffer(boundary)) == (3, 3)
    @test eltype(hil_frame_buffer(boundary)) == UInt16
    @test hil_boundary_status(boundary).frame_sequence == 0
end

@testset "Floating point camera buffer" begin
    floating, _ = Adapter.prepare_boundary(FIXTURE(false), wire(; adc=false), "/test-core")
    @test hil_frame_buffer(floating) == zeros(Float32, 2, 3)
end

@testset "One response per outstanding frame" begin
    boundary = lockstep()
    @test_throws ErrorException adopt_hil_command!(boundary, UInt64(1))
    @test step_hil_frame!(boundary) == 1
    @test all(==(20), hil_frame_buffer(boundary))
    @test_throws ErrorException step_hil_frame!(boundary)
    @test_throws ErrorException adopt_hil_command!(boundary, UInt64(2))
end

@testset "A rejected command leaves the frame outstanding" begin
    boundary = lockstep()
    step_hil_frame!(boundary)
    hil_command_buffer(boundary) .= [3, NaN]
    @test_throws ErrorException adopt_hil_command!(boundary, UInt64(1))
    @test hil_boundary_status(boundary).command_response_required
end

@testset "The next exposure uses a copy of the adopted command" begin
    boundary = lockstep()
    step_hil_frame!(boundary)
    hil_command_buffer(boundary) .= [3, 4]
    @test adopt_hil_command!(boundary, UInt64(1)) == 1
    hil_command_buffer(boundary) .= 17
    @test step_hil_frame!(boundary) == 2
    @test all(==(27), hil_frame_buffer(boundary))
end

@testset "Reset clears the buffers and the outstanding response" begin
    boundary = lockstep()
    step_hil_frame!(boundary)
    fill!(hil_command_buffer(boundary), 1)
    reset_hil_boundary!(boundary)
    @test all(iszero, hil_frame_buffer(boundary)) && all(iszero, hil_command_buffer(boundary))
    @test hil_boundary_status(boundary) ==
        (; frame_sequence=0, active_command_sequence=0, command_response_required=false, failed=false)
end

@testset "Plant fault $fault latches until reset" for (fault, reason) in (
        ("shape", "camera shape changed"), ("dtype", "camera element type changed"),
        ("raise", "plant step failed"))
    plant = FIXTURE()
    boundary = lockstep(plant)
    plant.fault = fault
    @test_throws reason step_hil_frame!(boundary)
    @test hil_boundary_status(boundary).failed
    @test_throws "exchange failed" step_hil_frame!(boundary)
    @test_throws "exchange failed" adopt_hil_command!(boundary, UInt64(1))
    reset_hil_boundary!(boundary)
    @test !hil_boundary_status(boundary).failed
end

@testset "Named mirror command adoption is atomic" begin
    plant = FIXTURE()
    named, cfg = Adapter.prepare_boundary(plant, named_wire(), "/test-core")
    @test cfg.command_scale == (; primary=2f0, secondary=0.5f0)
    @test step_hil_frame!(named) == 1
    named.command.primary .= 2
    named.command.secondary .= Inf
    @test_throws ErrorException adopt_hil_command!(named, UInt64(1))
    @test all(iszero, named.active_command.primary)
    named.command.secondary .= 3
    @test adopt_hil_command!(named, UInt64(1)) == 1
    @test step_hil_frame!(named) == 2
    @test all(==(27), named.frame)
    reset_hil_boundary!(named)
    @test all(iszero, named.active_command.secondary)
end

@testset "Acquisition mode selection" begin
    declaration = wire()
    @test Adapter.acquisition_mode(declaration) == "lockstep"
    @test Adapter.acquisition_mode(declaration, "free-running") == "free-running"
    @test Adapter.acquisition_mode(Dict("cameras" => [])) == "free-running"
    @test_throws ArgumentError Adapter.acquisition_mode(declaration, "unknown")
    @test_throws ArgumentError Adapter.acquisition_mode(Dict("cameras" => []), "lockstep")
end

@testset "Both acquisition modes require an absolute private socket path" begin
    declaration = wire()
    plant = FIXTURE()
    @test_throws ArgumentError Adapter.prepare_boundary(plant, declaration, "default")
    @test_throws ArgumentError Adapter.with_cameras(identity, plant, declaration, "default")
end

@testset "Lockstep declaration must match the plant" begin
    declaration = wire()
    plant = FIXTURE()
    @testset "$field" for (field, value) in ("command_count"=>3, "rate"=>[400, 1],
            "exposure_duration_ns"=>1_000_000, "frame_shape"=>[2, 3], "frame_encoding"=>"float32")
        @test_throws ArgumentError Adapter.prepare_boundary(
            plant, merge(declaration, Dict(field=>value)), "/test-core",
        )
    end
end

@testset "A lockstep exposure must finish within one step" begin
    declaration = wire()
    plant = FIXTURE()
    plant.cameras["wfs"].exposure_ns = 4_000_000
    @test_throws ArgumentError Adapter.prepare_boundary(
        plant, merge(declaration, Dict("exposure_duration_ns"=>4_000_000)), "/test-core",
    )
end

@testset "Free-running camera geometry and timing" begin
    plant = FIXTURE()
    cameras, _ = Adapter.single_camera_ports(wire())
    camera = only(cameras)
    @testset "$field = $value" for (field, value) in ("encoding"=>"bad", "encoding"=>"float32", "shape"=>[4, 3],
            "rate"=>[400, 1], "exposure_duration_ns"=>1_000_000, "roi_origin"=>[-1, 0])
        @test_throws ArgumentError Adapter.camera_stream(plant, merge(camera, Dict(field=>value)); single=true)
    end
end

@testset "A zero command scale is invalid" begin
    _, commands = Adapter.single_camera_ports(wire())
    @test_throws ArgumentError Adapter.command_stream(FIXTURE(), merge(only(commands), Dict("scale"=>0)))
end

@testset "Free-running session admission" begin
    declaration = wire()
    plant = FIXTURE()
    cameras, commands = Adapter.single_camera_ports(declaration)
    camera = only(cameras)
    for candidate in (
            merge(declaration, Dict("timeout_ns"=>0)),
            Dict("cameras"=>[camera, camera], "commands"=>commands),
            Dict("cameras"=>[camera], "commands"=>[]))
        @test_throws ArgumentError Adapter.with_cameras(identity, plant, candidate, "/test-core")
    end
end

@testset "ADC rounding" begin
    dst = zeros(UInt16, 2, 2)
    Adapter.copy_pixels!(dst, fill(5.4f0, 2, 2))
    @test all(==(5), dst)
end

@testset "Invalid ADC samples" begin
    dst = zeros(UInt16, 2, 2)
    @test_throws ArgumentError Adapter.copy_pixels!(dst, fill(-1f0, 2, 2))
    @test_throws ArgumentError Adapter.copy_pixels!(dst, fill(NaN32, 2, 2))
end

@testset "Command metadata follows the schema" begin
    for schema in (COMMAND_SCHEMA, "test/command/1")
        declaration = merge(wire(), Dict("command_schema"=>schema))
        boundary, _ = Adapter.prepare_boundary(FIXTURE(), declaration, "/test-core")
        records = AdaptiveOpticsSimPipeWireHIL.command_metadata(boundary, schema)
        @test isempty(records) == (schema != COMMAND_SCHEMA)
    end
end

include("private_core.jl")
