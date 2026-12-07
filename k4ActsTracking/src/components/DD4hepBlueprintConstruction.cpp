/*
 * Copyright (c) 2014-2024 Key4hep-Project.
 *
 * This file is part of Key4hep.
 * See https://key4hep.github.io/key4hep-doc/ for further info.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "DD4hepBlueprintConstruction.h"

#include <Acts/Definitions/Algebra.hpp>
#include <Acts/Definitions/Units.hpp>
#include <Acts/Geometry/Blueprint.hpp>
#include <Acts/Geometry/BlueprintBuilder.hpp>
#include <Acts/Geometry/BlueprintNode.hpp>
#include <Acts/Geometry/ContainerBlueprintNode.hpp>
#include <Acts/Geometry/CuboidVolumeBounds.hpp>
#include <Acts/Geometry/CylinderVolumeBounds.hpp>
#include <Acts/Geometry/Extent.hpp>
#include <Acts/Geometry/GeometryContext.hpp>
#include <Acts/Geometry/LayerBlueprintNode.hpp>
#include <Acts/Geometry/MaterialDesignatorBlueprintNode.hpp>
#include <Acts/Geometry/NavigationPolicyFactory.hpp>
#include <Acts/Geometry/StaticBlueprintNode.hpp>
#include <Acts/Geometry/TrackingVolume.hpp>
#include <Acts/Geometry/VolumeAttachmentStrategy.hpp>
#include <Acts/Navigation/TryAllNavigationPolicy.hpp>
#include <Acts/Surfaces/CylinderBounds.hpp>
#include <Acts/Surfaces/CylinderSurface.hpp>
#include <Acts/Surfaces/DiscSurface.hpp>
#include <Acts/Surfaces/LineBounds.hpp>
#include <Acts/Surfaces/PlaneSurface.hpp>
#include <Acts/Surfaces/RectangleBounds.hpp>
#include <Acts/Surfaces/Surface.hpp>
#include <Acts/Utilities/AxisDefinitions.hpp>
#include <Acts/Utilities/AxisSpec.hpp>
#include <ActsPlugins/DD4hep/BlueprintBuilder.hpp>
#include <ActsPlugins/DD4hep/DD4hepDetectorElement.hpp>
#include <ActsPlugins/Root/TGeoAxes.hpp>
#include <ActsPlugins/Root/TGeoSurfaceConverter.hpp>

#include <DD4hep/DD4hepUnits.h>
#include <DD4hep/Shapes.h>
#include <DD4hep/Volumes.h>
#include <DDRec/DetectorData.h>

#include <TGeoHype.h>
#include <TGeoMatrix.h>
#include <TGeoNode.h>
#include <TGeoTube.h>
#include <TGeoVolume.h>

#include <fmt/format.h>
#include <fmt/ranges.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using Acts::BlueprintNode;
using Acts::ContainerBlueprintNode;
using Acts::CylinderContainerBlueprintNode;
using Acts::LayerBlueprintNode;

using AxisDefinition = ActsPlugins::DD4hep::BlueprintBuilder::AxisDefinition;
using LayerGrouper = Acts::SensorLayerAssembler<ActsPlugins::DD4hep::DD4hepBackend>::LayerGrouper;
using LayerCustomizer = Acts::ElementLayerAssembler<ActsPlugins::DD4hep::DD4hepBackend>::LayerCustomizer;

using namespace Acts::UnitLiterals;
using enum Acts::AxisDirection;

/// @namespace Blueprints
///
/// This namespace contains some commonly used functionality for populating
/// detector concept blueprints below. Generally the functionality is
/// implemented according to the needs of the geometries that we try to convert.
/// Configuration is placed into "Spec" structs that usually contain
/// - a container name - this is the name of the DD4hep DetElement for a given
///   subdetector)
/// - a filter (regex) - this is the regex that will be used to filter out
///   (layer) DetElements from the subdetector DetElement containing them. These
///   DetElements will be converted to Acts::Surfaces and will be part of the
///   converted geometry
/// - an axis definition - these define the axes directions to use for the
///   transformation from global to local (or back) coordinate systems. (These
///   have been largely identified by trial & error so far.
/// - a layout - this is used to differentiate between DD4hep geometries where
///   the sensor level DetElements have not been grouped into layer DetElements
///   (see e.g. https://github.com/key4hep/k4geo/issues/548 and
///   https://github.com/key4hep/k4geo/issues/550). If the option Ungrouped is
///   used the grouping of these DetElements into layers is done via the
///   functionality to do this provided by Acts
///
/// These properties are usually available once for the barrel config and
/// (partially split) for the endcap configuration of a given detector. It is
/// also possible that it is split even more for (sub)detectors that are nested
/// inside each other.
///
/// In some cases an Ungroued layout is chosen even thoug the DD4hep geometry
/// has layer DetElements. The most common use case for this is to group two
/// layers in the DD4hep geometry into a double layer on the Acts side (e.g.
/// because otherwise the two enclosing cylinders would overlap).
namespace Blueprints {
/// Commonly used envelopes for blueprint construction below
const auto kTrackerEnvelope = Acts::ExtentEnvelope{}.set(AxisZ, {5_mm, 5_mm}).set(AxisR, {5_mm, 5_mm});
const auto kBarrelEnvelope = Acts::ExtentEnvelope{}.set(AxisZ, {5_mm, 5_mm}).set(AxisR, {1_mm, 1_mm});
const auto kTightBarrelEnvelope = Acts::ExtentEnvelope{}.set(AxisZ, {5_mm, 5_mm}).set(AxisR, {0.4_mm, 0.4_mm});
const auto kVertexEndcapEnvelope = Acts::ExtentEnvelope{}.set(AxisZ, {1_mm, 1_mm}).set(AxisR, {5_mm, 5_mm});
const auto kUngroupedVertexEndcapEnvelope =
    Acts::ExtentEnvelope{}.set(AxisZ, {0.5_mm, 0.5_mm}).set(AxisR, {5_mm, 5_mm});

/// Enum denoting whether a (subdetector) geometry has grouping (layer)
/// DetElements or whether the grouping into layers has to be done during the
/// conversoin.
enum class Layout { Grouped, Ungrouped };

/// A simple struct to contain the configuration for building a regular
/// detector where the barrel and the endcaps can be cleanly stacked along the
/// z-axis
struct TrackerSpec {
  std::string barrelContainer;           ///< Name of the DetElement containing the barrel
  AxisDefinition barrelAxes;             ///< The axes directions for the barrel sensors
  std::regex barrelFilter;               ///< The layer pattern to filter out barrel layers
  std::string endcapContainer;           ///< Name of the DetElement containing the endcaps
  AxisDefinition endcapAxes;             ///< The axes directions for the endcap sensors
  std::regex endcapPosFilter;            ///< The layer pattern to filter out positive endcap layers
  std::regex endcapNegFilter;            ///< The layer pattern to filter out negative endcap layers
  Layout endcapLayout = Layout::Grouped; ///< The layout for endcap construction
  Layout barrelLayout = Layout::Grouped; ///< The layout for barrel construction
};

const auto DoubleBarrelLayerVertexSpec = TrackerSpec{
    .barrelContainer = "VertexBarrel",
    .barrelAxes = "ZYX",
    .barrelFilter = std::regex{"layer_\\d+"},
    .endcapContainer = "VertexEndcap",
    .endcapAxes = "XZY",
    .endcapPosFilter = std::regex{"layer_pos\\d+"},
    .endcapNegFilter = std::regex{"layer_neg\\d+"},
};

const auto UngroupedDoubleBarrelLayerVertexSpec = TrackerSpec{
    .barrelContainer = "VertexBarrel",
    .barrelAxes = "ZYX",
    .barrelFilter = std::regex{"VertexBarrel_layer(\\d)_ladder\\d+"},
    .endcapContainer = "VertexEndcap",
    .endcapAxes = "XZY",
    .endcapPosFilter = std::regex{"layer(\\d+)_module\\d+_sensor\\d+_pos"},
    .endcapNegFilter = std::regex{"layer(\\d+)_module\\d+_sensor\\d+_neg"},
    .endcapLayout = Layout::Ungrouped,
    .barrelLayout = Layout::Ungrouped,
};

const auto OuterTrackerSpec = TrackerSpec{
    .barrelContainer = "OuterTrackerBarrel",
    .barrelAxes = "XYZ",
    .barrelFilter = std::regex{"layer\\d"},
    .endcapContainer = "OuterTrackerEndcap",
    .endcapAxes = "YXZ",
    .endcapPosFilter = std::regex{"layer_pos(\\d)"},
    .endcapNegFilter = std::regex{"layer_neg(\\d)"},
};

const auto UngroupedOuterTrackerSpec = TrackerSpec{
    .barrelContainer = "OuterTrackerBarrel",
    .barrelAxes = "XYZ",
    .barrelFilter = std::regex{"layer\\d"},
    .endcapContainer = "OuterTrackerEndcap",
    .endcapAxes = "YXZ",
    .endcapPosFilter = std::regex{"layer(\\d+)_module\\d+_sensor\\d+_pos"},
    .endcapNegFilter = std::regex{"layer(\\d+)_module\\d+_sensor\\d+_neg"},
    .endcapLayout = Layout::Ungrouped,
};

const auto UngroupedInnerTrackerSpec = TrackerSpec{
    .barrelContainer = "InnerTrackerBarrel",
    .barrelAxes = "XYZ",
    .barrelFilter = std::regex{"layer\\d"},
    .endcapContainer = "InnerTrackerEndcap",
    .endcapAxes = "YXZ",
    .endcapPosFilter = std::regex{"layer(\\d+)_module\\d+_sensor\\d+_pos"},
    .endcapNegFilter = std::regex{"layer(\\d+)_module\\d+_sensor\\d+_neg"},
    .endcapLayout = Layout::Ungrouped,
};

const auto SETSpec = TrackerSpec{
    .barrelContainer = "SET",
    .barrelAxes = "YZX",
    .barrelFilter = std::regex{"set_ladder_(\\d)_\\d_\\d+"},
    .endcapContainer = "<unused>",
    .endcapAxes = "XYZ",
    .endcapPosFilter = {},
    .endcapNegFilter = {},
    .endcapLayout = Layout::Grouped,
    .barrelLayout = Layout::Ungrouped,
};

/// A simple struct to hold configuration to build a tracker that is nested
/// such that a simple stacking in z does not work.
struct NestedInnerTrackerSpec {
  std::string barrelContainer{"InnerTrackerBarrel"};          ///< Name of the DetElement containing the barrel
  AxisDefinition barrelAxes{"XYZ"};                           ///< The axes directions for the barrel sensors
  std::regex barrelInnerFilter = std::regex{"layer[01]"};     ///< The layer pattern to filter the inner barrel layers
                                                              ///< that enclose the vertex detector
  std::regex barrelOuterFilter = std::regex{"layer2"};        ///< The layer pattern to filter the outer barrel
                                                              ///< layer(s) stacked around the inner barrel
  std::string endcapContainer{"InnerTrackerEndcap"};          ///< Name of the DetElement containing the endcaps
  AxisDefinition endcapAxes{"YXZ"};                           ///< The axes directions for the endcap sensors
  std::regex endcapPosInnerFilter = std::regex{"layer_pos0"}; ///< The layer pattern to filter the innermost
                                                              ///< positive endcap layers that protrude into
                                                              ///< the barrel radial envelope
  std::regex endcapPosOuterFilter = std::regex{"layer_pos[1-6]"}; ///< The layer pattern to filter the outer
                                                                  ///< positive endcap layers
  std::regex endcapNegInnerFilter = std::regex{"layer_neg0"};     ///< The layer pattern to filter the innermost
                                                                  ///< negative endcap layers that protrude into
                                                                  ///< the barrel radial envelope
  std::regex endcapNegOuterFilter = std::regex{"layer_neg[1-6]"}; ///< The layer pattern to filter the outer
                                                                  ///< negative endcap layers
  Layout layout = Layout::Grouped;
};

/// Barrel layers selected by @c filter inside the DetElement @c container
struct BarrelPart {
  std::string container; ///< Name of the DetElement containing the barrel layers
  std::regex filter;     ///< The layer pattern to filter the barrel layers
};

/// A passive DetElement (e.g. a support structure) that becomes a volume of its
/// own, see @c makePassivePart
struct PassivePart {
  std::string container; ///< Name of the DetElement containing it, empty for a top-level DetElement
  std::string name;      ///< Name of the passive DetElement
  /// Envelope applied to the volume; negative values cut it, e.g. where the
  /// element reaches into a neighbouring volume
  Acts::ExtentEnvelope envelope = Acts::ExtentEnvelope::Zero();
};

/// A simple struct to hold configuration to build a tracker whose outermost
/// barrel reaches the endcaps in z, but sits radially outside of them, so
/// that it has to enclose the endcaps (and whatever sits between them) as a
/// separate shell.
struct ShellTrackerSpec {
  BarrelPart shellBarrel;                                ///< Barrel layer(s) enclosing the endcaps
  AxisDefinition barrelAxes;                             ///< The axes directions for the barrel sensors
  Acts::ExtentEnvelope barrelEnvelope = kBarrelEnvelope; ///< Envelope of the shell barrel layers
  std::string endcapContainer;                           ///< Name of the DetElement containing both endcap sides
  std::string endcapPosSide; ///< Name of the positive side DetElement inside @c endcapContainer
  std::string endcapNegSide; ///< Name of the negative side DetElement inside @c endcapContainer
  std::regex endcapFilter;   ///< The layer pattern to filter the endcap layers of one side
  AxisDefinition endcapAxes; ///< The axes directions for the endcap sensors
  Acts::ExtentEnvelope endcapEnvelope = kVertexEndcapEnvelope; ///< Envelope of the endcap layers
  /// Passive elements stacked radially with the shell barrel layers, e.g.
  /// support tubes between or support rings inside the barrel layers
  std::vector<PassivePart> shellBarrelPassives = {};
  /// Passive elements stacked along z with the endcap sides and the central
  /// node, e.g. end plates outside the outermost endcap layers
  std::vector<PassivePart> centralPassives = {};
};

/// A shell tracker whose central node is made of barrel layers
struct ShellVertexSpec {
  std::vector<BarrelPart> centralBarrel; ///< Barrel layers that end in z before the first disk
  /// Passive elements stacked radially with the central barrel layers, e.g.
  /// support tubes; like those they have to end in z before the first disk
  std::vector<PassivePart> centralBarrelPassives = {};
  /// Shell barrel and endcaps; its barrelAxes apply to all barrel layers. Only
  /// the outermost layer of @c shell.shellBarrel becomes the shell, i.e. the
  /// one with the highest layer number (capture group 1 of its filter); the
  /// other layers of that container join the central barrel.
  ShellTrackerSpec shell;
};

/// The IDEA/ALLEGRO vertex detector (VertexComplete_o1_v04 in k4geo). Its
/// barrel is split into VertexInnerBarrel (r < 40 mm) and VertexOuterBarrel,
/// whose outermost layer overlaps the first disk in z (layer_4_1 at r = 316 mm
/// in IDEA_o1_v04) while the others end before it. The layer numbers of
/// VertexOuterBarrel continue those of VertexInnerBarrel and thus depend on
/// the number of inner layers, so they are taken from the geometry. The disk
/// layers are named the same on both sides, so the sides are told apart by
/// their DetElement. The carbon fibre support tube around the inner barrel
/// (VertexInnerBarrel_tube, r = 50 mm) is 278 mm long and thus reaches into the
/// first disk (sensors from |z| = 267 mm); its volume is cut 13 mm short at
/// both ends so that it ends before the disk volume. The disk supports get no
/// volume of their own: two of them sit inside the disk layers, the third
/// directly behind the first disk.
const auto IDEAVertexSpec = ShellVertexSpec{
    .centralBarrel = {{"VertexInnerBarrel", std::regex{"layer_\\d+_\\d+"}}},
    .centralBarrelPassives = {{"VertexInnerBarrel_tube", "layer_0_1",
                               Acts::ExtentEnvelope{}.set(AxisZ, {-13_mm, -13_mm})}},
    .shell =
        {
            .shellBarrel = {"VertexOuterBarrel", std::regex{"layer_(\\d+)_\\d+"}},
            .barrelAxes = "XYZ",
            .endcapContainer = "VertexDisks",
            .endcapPosSide = "side1",
            .endcapNegSide = "side-1",
            .endcapFilter = std::regex{"layer\\d+"},
            .endcapAxes = "XYZ",
        },
};

/// The IDEA/ALLEGRO silicon wrapper (SiliconWrapper_o1_v02 in k4geo). The
/// barrel encloses the disks, which sit in z next to the drift chamber. Each
/// layer of the two barrel double layers is its own DetElement (layer_10 and
/// up are passive supports); the two layers of a double layer are only 2 mm
/// apart, hence the tight radial envelope. The barrel sensors end at
/// |z| = 2400 mm, only 2.6 mm before the preshower endcaps, hence also the
/// short envelope in z. The disk layers are named the same on both sides.
/// Two of the passive barrel supports get a volume of their own: the carbon
/// fibre rings the barrel rests on (layer_14_1, r = 2040-2045 mm, between the
/// drift chamber and the barrel) and the support tube between the two double
/// layers (layer_17_1, r = 2057.5-2067.5 mm). The stave supports (layer_10_1
/// to layer_13_1) overlap the sensor layers radially and the disk supports
/// sit inside the disk layers, so they get none.
const auto IDEASiliconWrapperSpec = ShellTrackerSpec{
    .shellBarrel = {"SiWrB", std::regex{"layer_[01]_[12]"}},
    .barrelAxes = "XYZ",
    .barrelEnvelope = Acts::ExtentEnvelope{}.set(AxisZ, {1_mm, 1_mm}).set(AxisR, {0.4_mm, 0.4_mm}),
    .endcapContainer = "SiWrD",
    .endcapPosSide = "side1",
    .endcapNegSide = "side-1",
    .endcapFilter = std::regex{"layer\\d+"},
    .endcapAxes = "XYZ",
    .shellBarrelPassives = {{"SiWrB", "layer_14_1"}, {"SiWrB", "layer_17_1"}},
};

/// The IDEA preshower (muonSystemMuRWELL_o1_v01 in k4geo), one layer of
/// µ-RWELL chambers in the barrel and in each endcap; the gas slice of each
/// chamber is the sensor. Barrel and endcaps are both 32-gons with an inner
/// apothem of 2420 mm and overlap in z, so the endcap polygon sits just
/// inside the barrel polygon. Cylindrical volumes cannot follow that: the
/// endcap corners reach r = 2431 mm, while the barrel chambers start at
/// r = 2423 mm in the middle of each side. The endcap volumes are therefore
/// cut at r = 2421 mm by a negative outer envelope; the 32 corner tips of the
/// endcap chambers stick out into the barrel volume.
const auto IDEAPreshowerSpec = ShellTrackerSpec{
    .shellBarrel = {"Preshower-BarrelDE", std::regex{"Preshower-Barrel_DetectorLayerDE_\\d+"}},
    .barrelAxes = "YZX",
    .endcapContainer = "Preshower",
    .endcapPosSide = "PreshowerEndcapDE_1",
    .endcapNegSide = "PreshowerEndcapDE_-1",
    .endcapFilter = std::regex{"Preshower-EndcapDetectorLayer\\d+DE"},
    .endcapAxes = "YZX",
    .endcapEnvelope = Acts::ExtentEnvelope{}.set(AxisZ, {1_mm, 1_mm}).set(AxisR, {1_mm, -10_mm}),
};

const auto UngroupedNestedInnerTrackerSpec = NestedInnerTrackerSpec{
    .barrelContainer = "InnerTrackerBarrel",
    .barrelAxes = "XYZ",
    .barrelInnerFilter = std::regex{"layer[01]"},
    .barrelOuterFilter = std::regex{"layer2"},
    .endcapContainer = "InnerTrackerEndcap",
    .endcapAxes = "YXZ",
    .endcapPosInnerFilter = std::regex{"layer(0)_module\\d+_sensor\\d+_pos"},
    .endcapPosOuterFilter = std::regex{"layer([1-6])_module\\d+_sensor\\d+_pos"},
    .endcapNegInnerFilter = std::regex{"layer(0)_module\\d+_sensor\\d+_neg"},
    .endcapNegOuterFilter = std::regex{"layer([1-6])_module\\d+_sensor\\d+_neg"},
    .layout = Layout::Ungrouped,
};

/// @name Material designation
///
/// Acts projects the material of the full simulation geometry onto surfaces
/// that are explicitly marked up while the blueprint tree is built, using
/// @c Acts::MaterialDesignatorBlueprintNode. This replaces the markup JSON of
/// the Gen1 (TGeo) workflow: the receiving surfaces are designated here, in
/// code, instead of being addressed by geometry identifier.
///
/// Two Acts rules constrain which faces may be designated:
/// - a portal *shared* by two adjacent volumes (fused while stacking) may
///   carry material from only one of the two sides, and
/// - a face that a container has to *merge* while stacking its children may
///   not carry material at all; construction aborts if it does.
///
/// In a container stacked along r the children's cylinder faces are fused and
/// their disc faces are merged; in a container stacked along z it is the
/// other way around. The scheme below therefore designates, on every layer
/// volume, only the face pointing *towards* the interaction point: the inner
/// cylinder of a barrel layer, and the disc facing the IP for an endcap
/// layer. That face is the portal the layer shares with its inward
/// neighbour, so exactly one side of it is designated. The exception is a
/// layer whose IP-facing face is the *extreme* face of its container rather
/// than an interior one: that face becomes the container's own face and is
/// merged higher up the tree -- see @c LayerMaterial::skipInnermost.
/// @{

/// Binning of the material projected onto a cylindrical face. The axes use
/// deferred equidistant binning, so only the bin counts matter here.
const auto kCylinderMaterialBinning =
    std::pair{Acts::AxisSpec::DeferredEquidistant(20, AxisRPhi), Acts::AxisSpec::DeferredEquidistant(200, AxisZ)};

/// Binning of the material projected onto a disc face
const auto kDiscMaterialBinning =
    std::pair{Acts::AxisSpec::DeferredEquidistant(50, AxisR), Acts::AxisSpec::DeferredEquidistant(20, AxisPhi)};

namespace {
  /// Wrap @p child in a material designator marking @p face of the child's
  /// volume as a receiver for the projected material.
  ///
  /// The binning follows from the face: cylindrical faces are binned in
  /// (rphi, z), disc faces in (r, phi).
  ///
  /// @param child The node whose volume face should receive material
  /// @param name  Name of the designator node (used for debugging only)
  /// @param face  The face to designate
  ///
  /// @returns The designator node, to be added in place of @p child
  std::shared_ptr<BlueprintNode> withMaterial(std::shared_ptr<BlueprintNode> child, const std::string& name,
                                              Acts::CylinderVolumeBounds::Face face) {
    using enum Acts::CylinderVolumeBounds::Face;
    const auto& [loc0, loc1] =
        (face == InnerCylinder || face == OuterCylinder) ? kCylinderMaterialBinning : kDiscMaterialBinning;

    auto designator = std::make_shared<Acts::MaterialDesignatorBlueprintNode>(name);
    designator->configureFace(face, loc0, loc1);
    designator->addChild(std::move(child));
    return designator;
  }
} // namespace

/// Material designation for the layer volumes of a (sub)detector
struct LayerMaterial {
  /// Layers whose name matches this regex are left without material. Use it
  /// for a layer whose IP-facing face is the *extreme* face of its container
  /// rather than a portal shared with an inward neighbour, because that face
  /// is merged higher up the tree and would abort the construction.
  ///
  /// Note this is not simply "layer 0": whether the innermost layer's inner
  /// cylinder is the container extreme depends on what else sits in the same
  /// radial stack. In MAIA the outer-tracker and vertex barrels are plain
  /// layer stacks and do skip their innermost layer, while the inner-tracker
  /// barrel encloses the whole vertex detector, which makes its layer0 inner
  /// cylinder an interior (fused) portal that is safe to designate.
  ///
  /// The default (an empty regex) matches no layer name, so every layer is
  /// designated.
  std::regex skipInnermost{};
};

namespace {

  /// Find the DetElement @p name anywhere in the geometry.
  ///
  /// @throws std::invalid_argument naming the element if it does not exist,
  ///         e.g. in a detector variant without that subdetector
  dd4hep::DetElement requireDetElement(ActsPlugins::DD4hep::BlueprintBuilder& builder, const std::string& name) {
    const auto elem = builder.findDetElementByName(name);
    if (!elem.has_value()) {
      throw std::invalid_argument(fmt::format("DetElement '{}' not found in the geometry", name));
    }
    return elem.value();
  }

  /// Find the DetElement @p name below @p parent.
  ///
  /// @throws std::invalid_argument naming both elements if it does not exist
  dd4hep::DetElement requireDetElement(ActsPlugins::DD4hep::BlueprintBuilder& builder, const dd4hep::DetElement& parent,
                                       const std::string& name) {
    const auto elem = builder.findDetElementByName(parent, name);
    if (!elem.has_value()) {
      throw std::invalid_argument(fmt::format("DetElement '{}' not found below '{}'", name, parent.name()));
    }
    return elem.value();
  }

  /// Make the passive volume of @p part, see @c PassivePart.
  ///
  /// @param builder Blueprint builder driving the construction
  /// @param part    The passive DetElement and the envelope of its volume
  ///
  /// @returns The node of the passive volume, named "<container>|<name>", or
  ///          "<name>" for a top-level DetElement
  std::shared_ptr<Acts::StaticBlueprintNode> makePassivePart(ActsPlugins::DD4hep::BlueprintBuilder& builder,
                                                             const PassivePart& part) {
    if (part.container.empty()) {
      return builder.makePassiveElement(requireDetElement(builder, part.name), part.name, part.envelope);
    }
    return builder.makePassiveElement(requireDetElement(builder, requireDetElement(builder, part.container), part.name),
                                      fmt::format("{}|{}", part.container, part.name), part.envelope);
  }

  /// Build an `onLayer` customizer that designates @p face of every layer
  /// volume as a material receiver, on top of whatever @p customize does.
  ///
  /// Layers are matched against @c LayerMaterial::skipInnermost by their
  /// DD4hep DetElement name where one exists (the Grouped layouts), and by the
  /// blueprint node name otherwise (the Ungrouped layouts, where the layers are
  /// assembled from sensors and carry the group label from @c makeLayerGrouper).
  ///
  /// @param material  The designation config; if unset the returned customizer
  ///                  only forwards to @p customize
  /// @param face      The (IP-facing) face to designate
  /// @param label     Prefix for the designator node names
  /// @param customize Layer customization to apply first (e.g. @c unsetXYCoG)
  LayerCustomizer designateLayers(const std::optional<LayerMaterial>& material, Acts::CylinderVolumeBounds::Face face,
                                  const std::string& label, LayerCustomizer customize = {}) {
    return [=, customize = std::move(customize)](const std::optional<dd4hep::DetElement>& elem,
                                                 std::shared_ptr<LayerBlueprintNode> layer) {
      const std::string layerName = elem.has_value() ? std::string{elem->name()} : layer->name();

      std::shared_ptr<BlueprintNode> node;
      if (customize) {
        node = customize(elem, std::move(layer));
      } else {
        node = std::move(layer);
      }

      if (!material.has_value() || std::regex_match(layerName, material->skipInnermost)) {
        return node;
      }
      return withMaterial(std::move(node), fmt::format("{}_{}_Material", label, layerName), face);
    };
  }

  /// @}

  /// Add a cylindrical beampipe to the passed node using the measures passed as arguments.
  ///
  /// We use this to enclose our actual beampipe because that is not a sipmle
  /// cylinder. However, we mainly need a surface / volume to attach the
  /// material of the beampipe, for which we use this cylindrical volume here.
  ///
  /// @param node The Blueprint container to which the beampipe should be added
  /// @param designateMaterial Whether the outer cylinder of the beampipe volume
  ///                          should receive material. This is the innermost
  ///                          portal of the whole tracker, shared all the way
  ///                          down to the innermost barrel layer, so it must be
  ///                          designated here and nowhere else.
  /// @param rMax The (initial) max radius of the cylinder
  /// @param halfZ the half-length in z of this cylinder
  void addCylindricalBeampipe(ContainerBlueprintNode& node, bool designateMaterial = false, double rMax = 10_mm,
                              double halfZ = 1000_mm) {
    std::shared_ptr<BlueprintNode> beampipe =
        std::make_shared<Acts::StaticBlueprintNode>(std::make_unique<Acts::TrackingVolume>(
            Acts::Transform3::Identity(), std::make_shared<Acts::CylinderVolumeBounds>(0_mm, rMax, halfZ), "Beampipe"));
    if (designateMaterial) {
      beampipe =
          withMaterial(std::move(beampipe), "Beampipe_Material", Acts::CylinderVolumeBounds::Face::OuterCylinder);
    }
    node.addChild(std::move(beampipe));

    // We want to pull the next volume in towards the beampipe to map material to
    // the correct places in the end. We need to ensure that the enclosing
    // cylinder contains the beampipe entirely.
    node.setAttachmentStrategy(Acts::VolumeAttachmentStrategy::First);
  }

  /// Look up the inner radius of the solenoid coil, in Acts units.
  ///
  /// Read from the envelope shape of the @c Solenoid DetElement rather than
  /// hard-coded, because detectors sharing a blueprint can place their coil very
  /// differently (MAIA_v0 has it at 1500 mm, inside the calorimeter, while
  /// MuSIC_v2 has it at 2055 mm, outside).
  ///
  /// @param builder Blueprint builder driving the construction
  ///
  /// @returns The inner radius, or nothing if the detector has no @c Solenoid
  ///          DetElement or its envelope is not a tube
  std::optional<double> findSolenoidInnerRadius(ActsPlugins::DD4hep::BlueprintBuilder& builder) {
    const auto detElem = builder.findDetElementByName("Solenoid");
    if (!detElem.has_value() || !detElem->placement().isValid()) {
      return std::nullopt;
    }
    const auto* tube = dynamic_cast<const TGeoTube*>(detElem->volume().solid().ptr());
    if (tube == nullptr) {
      return std::nullopt;
    }
    // DD4hep native lengths are cm, Acts works in mm
    return tube->GetRmin() * (Acts::UnitConstants::cm / dd4hep::cm);
  }

  /// Add a cylindrical volume covering the solenoid to the passed (radial)
  /// container node.
  ///
  /// Where the solenoid sits between the tracker and the calorimeter, every
  /// extrapolation to the calorimeter face crosses its coil -- several hundred
  /// mm of vacuum tank and conductor. Without a volume of its own that material
  /// has nowhere sensible to go: the radial stack stretches the outer tracker
  /// volume all the way out to the calorimeter, so the outer tracker's own outer
  /// cylinder ends up hard against the calorimeter face and the coil is left
  /// straddling a single volume with no boundary anywhere inside it.
  ///
  /// Inserting this volume splits that region in two, so that the outer
  /// tracker's outer cylinder lands where the tracker actually ends (at the
  /// coil's inner face) and this volume's outer cylinder marks the coil's outer
  /// face. Designating one of them on each side brackets the coil, which lets
  /// the mapping distribute the coil material across its thickness instead of
  /// lumping all of it at one edge.
  ///
  /// Only @p rMin is physical: the volume is created with a nominal thickness
  /// and half-length, and the enclosing radial stack expands it to meet whatever
  /// comes next (the calorimeter barrel), the same way the beampipe volume above
  /// is handled.
  ///
  /// @param node The Blueprint container to which the solenoid should be added
  /// @param rMin Inner radius of the solenoid coil
  /// @param designateMaterial Whether the outer cylinder of this volume should
  ///                          receive material
  void addCylindricalSolenoid(ContainerBlueprintNode& node, double rMin, bool designateMaterial = false) {
    std::shared_ptr<BlueprintNode> solenoid =
        std::make_shared<Acts::StaticBlueprintNode>(std::make_unique<Acts::TrackingVolume>(
            Acts::Transform3::Identity(), std::make_shared<Acts::CylinderVolumeBounds>(rMin, rMin + 1_mm, 1000_mm),
            "Solenoid"));
    if (designateMaterial) {
      solenoid =
          withMaterial(std::move(solenoid), "Solenoid_Material", Acts::CylinderVolumeBounds::Face::OuterCylinder);
    }
    node.addChild(std::move(solenoid));
  }

  /// Layer customizer function to force the Barrel onto the z-axis by not using
  /// the center of gravity for auto-sizing. This is useful for cases where the
  /// detectors have has an odd number of modules, which shifts them off the
  /// z-axis with the default sizing
  // Return type is the base BlueprintNodePtr (not the derived LayerBlueprintNode)
  // so the callback satisfies acts' OnLayerReturnsNode concept, which requires
  // the result to be exactly std::shared_ptr<BlueprintNode>. `return layer;`
  // upcasts implicitly.
  std::shared_ptr<BlueprintNode> unsetXYCoG(const std::optional<dd4hep::DetElement>&,
                                            std::shared_ptr<LayerBlueprintNode> layer) {
    layer->setUseCenterOfGravity(false, false, true);
    return layer;
  }

  /// Transform functions that are commonly used for the @c makeLayerGrouper
  /// below
  const std::string& identityKey(const std::string& m) { return m; }
  int doubleLayerKey(const std::string& m) { return std::stoi(m) / 2; }

  /// Capture group 1 of @p rgx in the name of @p elem or, failing that, of its
  /// closest ancestor whose name matches; std::nullopt if none does
  std::optional<std::string> matchSelfOrAncestor(dd4hep::DetElement elem, const std::regex& rgx) {
    for (; elem.isValid(); elem = elem.parent()) {
      std::smatch match;
      if (const std::string name = elem.name(); std::regex_match(name, match, rgx)) {
        return match[1].str();
      }
    }
    return std::nullopt;
  }

  /// The sensors for @c builder.layersFromSensors(): the sensitive DetElements in
  /// @p container that match @p filter or lie inside a DetElement that does (as
  /// in ACTS' Open Data Detector builder). The matching DetElement itself can be
  /// a passive module with the silicon as a child, e.g. in CLD's endcaps.
  std::vector<dd4hep::DetElement> findSensors(ActsPlugins::DD4hep::BlueprintBuilder& builder,
                                              const std::string& container, const std::regex& filter) {
    auto sensors = builder.resolveSensitives(builder.findDetElementByName(container).value());
    std::erase_if(sensors, [&](const dd4hep::DetElement& sensor) { return !matchSelfOrAncestor(sensor, filter); });
    return sensors;
  }

  /// Build a LayerGrouper that assigns sensor DetElements to named layer groups.
  ///
  /// The returned callable matches each DetElement name, or that of its closest
  /// matching ancestor, against @p groupRgx. Capture group 1 is extracted,
  /// optionally transformed by @p transformMatch, and appended to @p labelBase to
  /// form the group key (e.g. `"VertexBarrel|doubleLayer_0"`). Throws if no name
  /// matches.
  ///
  /// @param groupRgx      Regex with exactly one capture group selecting the
  ///                      layer index or identifier within the element name
  /// @param labelBase     Prefix for the resulting group label
  /// @param transformMatch Optional transform applied to capture group 1 before
  ///                       appending to @p labelBase (default: identity)
  ///
  /// @returns a closure (lambda) object that can be passed to groupBy
  template <typename TransformF = decltype(identityKey)>
  LayerGrouper makeLayerGrouper(std::regex groupRgx, std::string labelBase, TransformF transformMatch = identityKey) {
    return [=](const auto& e) {
      if (const auto key = matchSelfOrAncestor(e, groupRgx)) {
        return fmt::format("{}_{}", labelBase, transformMatch(*key));
      }
      throw std::invalid_argument(fmt::format("Could not match regex for grouping layers. DetElem name: {}", e.name()));
    };
  }

  /// Side of the interaction point an endcap lies on.
  enum class EndcapSide { Positive, Negative };

  /// Attachment strategy for the gaps between the layers of one endcap side.
  ///
  /// A gap goes to the layer closer to the IP, so that every layer volume
  /// begins just in front of its sensors and its IP-facing face, the material
  /// receiver, sits right in front of them, as in the barrels. The layers are
  /// stacked in increasing z, so that is the first of two neighbours on the
  /// positive side but the second on the negative side; @c First on both sides
  /// would put the negative-side receivers right behind the previous layer
  /// instead, and the material of each negative-side layer onto the receiver
  /// behind it.
  ///
  /// @param side The endcap side
  ///
  /// @returns The attachment strategy for that side
  Acts::VolumeAttachmentStrategy attachTowardsIP(EndcapSide side) {
    return side == EndcapSide::Positive ? Acts::VolumeAttachmentStrategy::First
                                        : Acts::VolumeAttachmentStrategy::Second;
  }

  /// Add one endcap side to @p parent using pre-grouped layer DetElements.
  ///
  /// Delegates to @c builder.layers().endcap(), which requires the layers to
  /// already be organised into dedicated DetElements matched by @p filter
  /// inside @p container.
  ///
  /// @param builder   Blueprint builder driving the construction
  /// @param parent    Node to attach the endcap side to
  /// @param container Name of the DetElement that contains the endcap layers
  /// @param filter    Regex selecting the relevant layer DetElements
  /// @param side      Side of the IP, see @c attachTowardsIP
  /// @param axes      Sensor coordinate axes for this endcap side
  /// @param envelope  Extent envelope applied to the resulting volume
  /// @param onLayer   Optional per-layer customization, e.g. from @c designateLayers
  void addGroupedEndcapSide(ActsPlugins::DD4hep::BlueprintBuilder& builder, Acts::BlueprintNode& parent,
                            const std::string& container, const std::regex& filter, EndcapSide side,
                            AxisDefinition axes, const Acts::ExtentEnvelope& envelope, LayerCustomizer onLayer = {}) {
    builder.layers()
        .endcap()
        .setSensorAxes(std::move(axes))
        .setContainer(container)
        .setLayerFilter(filter)
        .setEnvelope(envelope)
        .setAttachmentStrategy(attachTowardsIP(side))
        .onLayer(std::move(onLayer))
        .addTo(parent);
  }

  /// Add one endcap side to @p parent from the layer DetElements below the side
  /// DetElement @p side of @p container.
  ///
  /// Use this instead of @c addGroupedEndcapSide when the layers of both sides
  /// carry the same names, so that a layer filter alone cannot tell them apart.
  ///
  /// @param builder   Blueprint builder driving the construction
  /// @param parent    Node to attach the endcap side to
  /// @param container Name of the DetElement that contains both sides
  /// @param sideName  Name of the side DetElement inside @p container
  /// @param side      Side of the IP, see @c attachTowardsIP
  /// @param filter    Regex selecting the layer DetElements of this side
  /// @param axes      Sensor coordinate axes for this endcap side
  /// @param envelope  Extent envelope applied to the resulting volume
  /// @param onLayer   Optional per-layer customization, e.g. from @c designateLayers
  void addGroupedEndcapSideFromSideElement(ActsPlugins::DD4hep::BlueprintBuilder& builder, Acts::BlueprintNode& parent,
                                           const std::string& container, const std::string& sideName, EndcapSide side,
                                           const std::regex& filter, AxisDefinition axes,
                                           const Acts::ExtentEnvelope& envelope, LayerCustomizer onLayer = {}) {
    const auto sideElem = requireDetElement(builder, requireDetElement(builder, container), sideName);
    builder.layers()
        .endcap()
        .setSensorAxes(std::move(axes))
        .setContainer(sideElem)
        .setContainerName(fmt::format("{}|{}", container, sideName))
        .setLayerFilter(filter)
        .setEnvelope(envelope)
        .setAttachmentStrategy(attachTowardsIP(side))
        .onLayer(std::move(onLayer))
        .addTo(parent);
  }

  /// Add one endcap side to @p parent by collecting sensor DetElements and
  /// grouping them into layers via @c builder.layersFromSensors().
  ///
  /// Use this when sensors have not been placed into dedicated layer
  /// DetElements.  The grouper is built with @p labelPrefix as the label base
  /// and @p keyXform to convert capture group 1 of @p filter to a group key.
  ///
  /// @param builder     Blueprint builder driving the construction
  /// @param parent      Node to attach the endcap side to
  /// @param container   Name of the DetElement that contains the sensors
  /// @param filter      Regex selecting the sensor DetElements or the modules
  ///                    containing them; capture group 1 is used as the layer
  ///                    discriminator
  /// @param side        Side of the IP, see @c attachTowardsIP
  /// @param axes        Sensor coordinate axes for this endcap side
  /// @param labelPrefix Prefix passed to @c makeLayerGrouper as the label base
  /// @param envelope    Extent envelope applied to the resulting volume
  /// @param keyXform    Transform applied to capture group 1 to derive the
  ///                    group key (default: identity)
  /// @param onLayer     Optional per-layer customization, e.g. from @c designateLayers
  void addUngroupedEndcapSide(
      ActsPlugins::DD4hep::BlueprintBuilder& builder, Acts::BlueprintNode& parent, const std::string& container,
      const std::regex& filter, EndcapSide side, AxisDefinition axes, const std::string& labelPrefix,
      const Acts::ExtentEnvelope& envelope,
      std::function<std::string(const std::string&)> keyXform = [](const std::string& m) { return m; },
      LayerCustomizer onLayer = {}) {
    auto sensors = findSensors(builder, container, filter);
    auto grouper = makeLayerGrouper(filter, labelPrefix, std::move(keyXform));
    builder.layersFromSensors()
        .endcap()
        .setSensorAxes(std::move(axes))
        .setContainerName(container)
        .setSensors(std::move(sensors))
        .groupBy(std::move(grouper))
        .setEnvelope(envelope)
        .setAttachmentStrategy(attachTowardsIP(side))
        .onLayer(std::move(onLayer))
        .addTo(parent);
  }

  /// Add both endcap sides (pos and neg) to @p parent, dispatching on @p layout.
  ///
  /// @param builder   Blueprint builder driving the construction
  /// @param parent    Node to attach the endcap sides to
  /// @param container Name of the DetElement containing the endcap layers/sensors
  /// @param posFilter Regex selecting the positive-side layers or sensors
  /// @param negFilter Regex selecting the negative-side layers or sensors
  /// @param axes      Sensor coordinate axes for the endcap sides
  /// @param layout    Grouped or Ungrouped dispatch
  /// @param envelope  Extent envelope applied to the resulting volumes
  /// @param posLabel  Label prefix for the positive side (Ungrouped path only)
  /// @param negLabel  Label prefix for the negative side (Ungrouped path only)
  /// @param keyXform  Transform applied to capture group 1 (Ungrouped path only)
  /// @param material  If set, designate the IP-facing disc of every endcap
  ///                  layer as a material receiver. That is the negative disc
  ///                  on the positive side and vice versa.
  template <typename MatchTransformF = decltype(identityKey)>
  void addBothEndcapSides(ActsPlugins::DD4hep::BlueprintBuilder& builder, Acts::BlueprintNode& parent,
                          const std::string& container, const std::regex& posFilter, const std::regex& negFilter,
                          AxisDefinition axes, Layout layout, const Acts::ExtentEnvelope& envelope,
                          const std::string& posLabel = "", const std::string& negLabel = "",
                          MatchTransformF keyXform = identityKey,
                          const std::optional<LayerMaterial>& material = std::nullopt) {
    using enum Acts::CylinderVolumeBounds::Face;
    auto onPos = designateLayers(material, NegativeDisc, container);
    auto onNeg = designateLayers(material, PositiveDisc, container);

    if (layout == Layout::Grouped) {
      addGroupedEndcapSide(builder, parent, container, posFilter, EndcapSide::Positive, axes, envelope,
                           std::move(onPos));
      addGroupedEndcapSide(builder, parent, container, negFilter, EndcapSide::Negative, axes, envelope,
                           std::move(onNeg));
    } else {
      addUngroupedEndcapSide(builder, parent, container, posFilter, EndcapSide::Positive, axes, posLabel, envelope,
                             keyXform, std::move(onPos));
      addUngroupedEndcapSide(builder, parent, container, negFilter, EndcapSide::Negative, axes, negLabel, envelope,
                             keyXform, std::move(onNeg));
    }
  }

  /// Build a grouped barrel blueprint node from a raw builder chain.
  ///
  /// Owns the single repeated builder chain for grouped barrel construction.
  /// All five grouped barrel call sites delegate here.
  ///
  /// @param builder   Blueprint builder driving the construction
  /// @param container Name of the DetElement containing the barrel layers
  /// @param filter    Regex selecting the layer DetElements
  /// @param axes      Sensor coordinate axes for the barrel
  /// @param envelope  Extent envelope applied to the resulting volume
  /// @param material  If set, designate the inner cylinder of every barrel
  ///                  layer as a material receiver
  ///
  /// @returns The barrel blueprint node
  std::shared_ptr<ContainerBlueprintNode>
  makeGroupedBarrel(ActsPlugins::DD4hep::BlueprintBuilder& builder, const std::string& container,
                    const std::regex& filter, AxisDefinition axes, const Acts::ExtentEnvelope& envelope,
                    const std::optional<LayerMaterial>& material = std::nullopt) {
    return builder.layers()
        .barrel()
        .setSensorAxes(std::move(axes))
        .setLayerFilter(filter)
        .setContainer(container)
        .setEnvelope(envelope)
        .setAttachmentStrategy(Acts::VolumeAttachmentStrategy::First)
        .onLayer(designateLayers(material, Acts::CylinderVolumeBounds::Face::InnerCylinder, container, unsetXYCoG))
        .build();
  }

  /// Make a barrel blueprint node for a generic cylindrical detector.
  ///
  /// Uses the pre-grouped layer DetElements directly (via @c layers()), so
  /// the barrel layers must already be organised into dedicated DetElements
  /// matching @p spec.barrelFilter inside @p spec.barrelContainer.
  ///
  /// @param builder  The Blueprint builder that drives the construction
  /// @param spec     Configuration spec (barrelContainer, barrelAxes,
  ///                 barrelFilter used; endcap fields ignored)
  /// @param envelope Extent envelope applied to the resulting volume
  /// @param material If set, designate the inner cylinder of every barrel layer
  ///                 as a material receiver
  ///
  /// @returns The barrel blueprint node
  template <typename MatchTransformF = decltype(identityKey)>
  std::shared_ptr<ContainerBlueprintNode>
  makeBarrel(ActsPlugins::DD4hep::BlueprintBuilder& builder, const TrackerSpec& spec,
             const Acts::ExtentEnvelope& envelope = kBarrelEnvelope, MatchTransformF keyXform = identityKey,
             const std::optional<LayerMaterial>& material = std::nullopt) {
    if (spec.barrelLayout == Layout::Grouped) {
      return makeGroupedBarrel(builder, spec.barrelContainer, spec.barrelFilter, spec.barrelAxes, envelope, material);
    }

    auto barrelLayerElems = findSensors(builder, spec.barrelContainer, spec.barrelFilter);
    const auto doubleLayerName =
        makeLayerGrouper(spec.barrelFilter, fmt::format("{}|doubleLayer", spec.barrelContainer), keyXform);

    return builder.layersFromSensors()
        .barrel()
        .setEnvelope(envelope)
        .setAttachmentStrategy(Acts::VolumeAttachmentStrategy::First)
        .setSensorAxes(spec.barrelAxes)
        .setSensors(std::move(barrelLayerElems))
        .groupBy(doubleLayerName)
        .setContainerName(spec.barrelContainer)
        .onLayer(designateLayers(material, Acts::CylinderVolumeBounds::Face::InnerCylinder, spec.barrelContainer,
                                 unsetXYCoG))
        .build();
  }

  /// Attach endcaps to an existing barrel node to form a complete cylindrical
  /// detector node stacked along the z-axis.
  ///
  /// Dispatches on @p spec.layout: Grouped uses pre-existing layer DetElements
  /// directly; Ungrouped collects sensor DetElements and groups them internally.
  ///
  /// @param builder       The Blueprint builder that drives the construction
  /// @param barrel        The barrel blueprint node to attach the endcaps to
  /// @param spec          Endcap configuration (container name, axes, pos/neg filters,
  ///                      layout); barrel fields of the spec are ignored
  /// @param containerName Name of the resulting top-level cylinder container node
  /// @param material      If set, designate the IP-facing disc of every endcap
  ///                      layer as a material receiver
  /// @param keyXform      Transform applied to capture group 1 of the filter regex
  ///                      to derive the layer-group key (Ungrouped path only)
  std::shared_ptr<CylinderContainerBlueprintNode> attachEndcaps(
      ActsPlugins::DD4hep::BlueprintBuilder& builder, std::shared_ptr<ContainerBlueprintNode>&& barrel,
      const TrackerSpec& spec, const std::string& containerName,
      const std::optional<LayerMaterial>& material = std::nullopt,
      std::function<std::string(const std::string&)> keyXform = [](const std::string& m) {
        return std::to_string(std::stoi(m) / 2);
      }) {
    using enum Acts::CylinderVolumeBounds::Face;
    auto node = std::make_shared<CylinderContainerBlueprintNode>(containerName, AxisZ);
    node->addChild(barrel);

    auto onPos = designateLayers(material, NegativeDisc, spec.endcapContainer);
    auto onNeg = designateLayers(material, PositiveDisc, spec.endcapContainer);

    if (spec.endcapLayout == Layout::Grouped) {
      addGroupedEndcapSide(builder, *node, spec.endcapContainer, spec.endcapPosFilter, EndcapSide::Positive,
                           spec.endcapAxes, kVertexEndcapEnvelope, std::move(onPos));
      addGroupedEndcapSide(builder, *node, spec.endcapContainer, spec.endcapNegFilter, EndcapSide::Negative,
                           spec.endcapAxes, kVertexEndcapEnvelope, std::move(onNeg));
    } else {
      addUngroupedEndcapSide(builder, *node, spec.endcapContainer, spec.endcapPosFilter, EndcapSide::Positive,
                             spec.endcapAxes, fmt::format("{}|doubleLayer_pos", spec.endcapContainer),
                             kUngroupedVertexEndcapEnvelope, keyXform, std::move(onPos));
      addUngroupedEndcapSide(builder, *node, spec.endcapContainer, spec.endcapNegFilter, EndcapSide::Negative,
                             spec.endcapAxes, fmt::format("{}|doubleLayer_neg", spec.endcapContainer),
                             kUngroupedVertexEndcapEnvelope, std::move(keyXform), std::move(onNeg));
    }
    return node;
  }

  /// Make the Acts volumes for a regular tracker consisting of a barrel and two
  /// endcaps that can be cleanly stacked along the z-axis without nesting.
  ///
  /// This is the simple case where all endcap layers fit within the z-extent of
  /// the barrel, i.e. no endcap layer protrudes into the radial envelope of the
  /// barrel layers. The barrel and both endcaps are stacked along z inside a
  /// single container node. Dispatches on @p spec.layout for grouped vs.
  /// ungrouped endcap sensor DetElements.
  ///
  /// @param builder     The Blueprint builder that drives the construction
  /// @param spec        The configuration spec defining the barrel and endcap
  ///                    container names, sensor axes, layer filters, and layout
  /// @param trackerName The name of the resulting top-level tracker node
  /// @param barrelMaterial If set, designate the inner cylinder of every barrel
  ///                       layer as a material receiver
  /// @param endcapMaterial If set, designate the IP-facing disc of every endcap
  ///                       layer as a material receiver
  ///
  /// The space between the endcaps' inner radius and the first barrel layer
  /// becomes a gap volume instead of part of that layer, so the layer's inner
  /// cylinder stays at its sensors and can carry the layer's own material.
  ///
  /// @returns The tracker blueprint node
  std::shared_ptr<CylinderContainerBlueprintNode>
  makeRegularTracker(ActsPlugins::DD4hep::BlueprintBuilder& builder, const TrackerSpec& spec,
                     const std::string& trackerName, const std::optional<LayerMaterial>& barrelMaterial = std::nullopt,
                     const std::optional<LayerMaterial>& endcapMaterial = std::nullopt) {
    auto tracker = std::make_shared<CylinderContainerBlueprintNode>(trackerName, AxisZ);
    auto barrel = makeBarrel(builder, spec, kTrackerEnvelope, identityKey, barrelMaterial);
    barrel->setResizeStrategies(Acts::VolumeResizeStrategy::Gap, Acts::VolumeResizeStrategy::Expand);
    tracker->addChild(barrel);
    addBothEndcapSides(builder, *tracker, spec.endcapContainer, spec.endcapPosFilter, spec.endcapNegFilter,
                       spec.endcapAxes, spec.endcapLayout, kTrackerEnvelope,
                       fmt::format("{}|layer_pos", spec.endcapContainer),
                       fmt::format("{}|layer_neg", spec.endcapContainer), identityKey, endcapMaterial);
    return tracker;
  }

  /// Make a nested inner tracker that encloses the vertex.
  ///
  /// Nesting in this case means that at least one of the endcap layers
  /// protrudes into the cylinder described by the barrel layers. This makes it
  /// necessary to stack the volumes surrounding the layers in the correct order
  /// in r and z to avoid overlapping volumes.
  ///
  /// For this specific case the tracker can only be nested "once" this means
  /// that it looks something like the following.
  ///
  ///      b                                            b
  ///      a                                            a
  ///      r   endcap(Pos|Neg)OuterFilter               r
  ///      r    ⌄  ⌄  ⌄                       ⌄  ⌄  ⌄   r
  ///      r    |  |  | ───────────────────── |  |  | < e
  ///      e    |  |  | ───────────────────── |  |  | < l
  ///      l >  |  |  |  |  | ───────── |  |  |  |  |   O
  ///      I >  |  |  |  |  | ───────── |  |  |  |  |   u
  ///      n    |  |  |  |  |           |  |  |  |  |   t
  ///      n    |  |  |  |  |    VTX    |  |  |  |  |   e
  ///      e    |  |  |  |  |           |  |  |  |  |   r
  ///      r >  |  |  |  |  | ───────── |  |  |  |  |   F
  ///      F >  |  |  |  |  | ───────── |  |  |  |  |   i
  ///      i    |  |  | ───────────────────── |  |  | < l
  ///      l    |  |  | ───────────────────── |  |  | < t
  ///      t                                            e
  ///      e             ^  ^           ^  ^            r
  ///      r             endcap(Pos|Neg)InnerFilter
  ///
  /// The labels correspond to the members of the NestedInnerTrackerSpec.
  /// Dispatches on @p spec.layout for grouped vs. ungrouped endcap sensors.
  ///
  /// @param builder  The Blueprint builder that drives the construction
  /// @param vertex   The vertex detector blueprint node
  /// @param spec     The spec for defining how the nesting is done specifically
  ///                 for this detector
  /// @param barrelMaterial If set, designate the inner cylinder of every barrel
  ///                       layer as a material receiver
  /// @param endcapMaterial If set, designate the IP-facing disc of every endcap
  ///                       layer as a material receiver
  ///
  /// @returns The inner tracker blueprint node
  std::shared_ptr<CylinderContainerBlueprintNode>
  makeNestedInnerTracker(ActsPlugins::DD4hep::BlueprintBuilder& builder,
                         std::shared_ptr<CylinderContainerBlueprintNode>&& vertex,
                         const NestedInnerTrackerSpec& spec = NestedInnerTrackerSpec{},
                         const std::optional<LayerMaterial>& barrelMaterial = std::nullopt,
                         const std::optional<LayerMaterial>& endcapMaterial = std::nullopt) {
    // We have to create the inner tracker in several steps, because the inner
    // most endcap layer protrudes into the envelope that is created by the
    // outermost barrel layer. That creates an overlap in z while stacking.
    // Hence, we build it in steps grouping the innermost two layers of the
    // barrel and the innermost layer of the endcap into an "inner" inner
    // tracker (stacking them along z), we then stack the last barrel layer
    // along r, before stacking the remaining endcap layers along z.
    // Additionally, we have to first put the whole vertex detector inside the
    // two innermost InnerTrackerBarrel layers because the outermost vertex
    // layer extends further in r, than the innermost border of the InnerTracker
    // endcaps. Hence, we also need to stack them in the correct order.
    auto innerInnerBarrel = makeGroupedBarrel(builder, spec.barrelContainer, spec.barrelInnerFilter, spec.barrelAxes,
                                              kTrackerEnvelope, barrelMaterial);
    innerInnerBarrel->addChild(vertex);

    auto innerInnerTracker = std::make_shared<CylinderContainerBlueprintNode>("InnerInnerTracker", AxisZ);
    innerInnerTracker->addChild(innerInnerBarrel);

    addBothEndcapSides(builder, *innerInnerTracker, spec.endcapContainer, spec.endcapPosInnerFilter,
                       spec.endcapNegInnerFilter, spec.endcapAxes, spec.layout, kTrackerEnvelope,
                       fmt::format("{}|layer_pos", spec.endcapContainer),
                       fmt::format("{}|layer_neg", spec.endcapContainer), identityKey, endcapMaterial);

    auto innerTracker = std::make_shared<CylinderContainerBlueprintNode>("InnerTracker", AxisZ);
    innerTracker->addCylinderContainer("InnerTrackerBarrel", AxisR, [&](auto& innerBarrel) {
      innerBarrel.addChild(innerInnerTracker);
      auto outerBarrel = makeGroupedBarrel(builder, spec.barrelContainer, spec.barrelOuterFilter, spec.barrelAxes,
                                           kTrackerEnvelope, barrelMaterial);
      innerBarrel.addChild(outerBarrel);
    });

    addBothEndcapSides(builder, *innerTracker, spec.endcapContainer, spec.endcapPosOuterFilter,
                       spec.endcapNegOuterFilter, spec.endcapAxes, spec.layout, kTrackerEnvelope,
                       fmt::format("{}|layer_pos", spec.endcapContainer),
                       fmt::format("{}|layer_neg", spec.endcapContainer), identityKey, endcapMaterial);

    return innerTracker;
  }

  /// Make a tracker whose outermost barrel encloses the endcaps.
  ///
  /// @p centralNode is placed between the two endcap sides along z, together
  /// with the passive volumes of @c spec.centralPassives. The shell
  /// barrel, together with the passive volumes of @c spec.shellBarrelPassives,
  /// is then stacked radially around that z-stack.
  ///
  /// The gaps between the endcap sides and @p centralNode are filled with gap
  /// volumes. Extending a neighbour instead would break the symmetry: with
  /// @c First the negative endcap side would grow towards the IP, moving the
  /// IP-facing face of its innermost layer (its material receiver) away from
  /// the sensors, while on the positive side @p centralNode would grow.
  ///
  /// @param builder     The Blueprint builder that drives the construction
  /// @param spec        Configuration spec
  /// @param centralNode The node between the endcap sides, e.g. inner barrel
  ///                    layers or a drift chamber. If null, a gap volume
  ///                    fills the space between the endcap sides.
  /// @param name        Name of the resulting container node
  ///
  /// @returns The tracker blueprint node
  std::shared_ptr<CylinderContainerBlueprintNode> makeShellTracker(ActsPlugins::DD4hep::BlueprintBuilder& builder,
                                                                   const ShellTrackerSpec& spec,
                                                                   std::shared_ptr<BlueprintNode> centralNode,
                                                                   const std::string& name) {
    auto tracker = std::make_shared<CylinderContainerBlueprintNode>(name, AxisR);
    tracker->setAttachmentStrategy(Acts::VolumeAttachmentStrategy::First);

    tracker->addCylinderContainer(name + "Central", AxisZ, [&](auto& central) {
      central.setAttachmentStrategy(Acts::VolumeAttachmentStrategy::Gap);
      addGroupedEndcapSideFromSideElement(builder, central, spec.endcapContainer, spec.endcapNegSide,
                                          EndcapSide::Negative, spec.endcapFilter, spec.endcapAxes,
                                          spec.endcapEnvelope);
      if (centralNode) {
        central.addChild(std::move(centralNode));
      }
      addGroupedEndcapSideFromSideElement(builder, central, spec.endcapContainer, spec.endcapPosSide,
                                          EndcapSide::Positive, spec.endcapFilter, spec.endcapAxes,
                                          spec.endcapEnvelope);
      // The stack sorts its children along z
      for (const auto& passive : spec.centralPassives) {
        central.addChild(makePassivePart(builder, passive));
      }
    });

    auto barrel = makeGroupedBarrel(builder, spec.shellBarrel.container, spec.shellBarrel.filter, spec.barrelAxes,
                                    spec.barrelEnvelope);
    // The stack sorts its children by radius
    for (const auto& passive : spec.shellBarrelPassives) {
      barrel->addChild(makePassivePart(builder, passive));
    }
    tracker->addChild(std::move(barrel));
    return tracker;
  }

  /// Split the layer DetElements selected by @p part into the outermost layer
  /// and the others.
  ///
  /// The outermost layer is the one with the highest layer number, read from
  /// capture group 1 of @p part.filter. Several layer DetElements may share
  /// that number (e.g. the two sides of a layer), they all count as outermost.
  ///
  /// @param builder The Blueprint builder that drives the construction
  /// @param part    The container and the layer filter with the layer number
  ///                as capture group 1
  ///
  /// @returns Filters matching exactly the layers below the highest number
  ///          (std::nullopt if there are none) and those with the highest number
  ///
  /// @throws std::invalid_argument if no layer matches the filter
  std::pair<std::optional<std::regex>, std::regex> splitOutermostLayer(ActsPlugins::DD4hep::BlueprintBuilder& builder,
                                                                       const BarrelPart& part) {
    std::map<int, std::vector<std::string>> namesByNumber;
    for (const auto& layer :
         builder.findDetElementByNamePattern(requireDetElement(builder, part.container), part.filter)) {
      const std::string name = layer.name();
      std::smatch match;
      std::regex_match(name, match, part.filter);
      namesByNumber[std::stoi(match[1].str())].push_back(name);
    }
    if (namesByNumber.empty()) {
      throw std::invalid_argument(fmt::format("No layer DetElement in '{}' matches the layer filter", part.container));
    }
    // A filter matching exactly the given layer names
    const auto exactly = [](std::vector<std::string> names) {
      const std::regex special{R"([.^$|()\[\]{}*+?\\])"};
      for (auto& name : names) {
        name = std::regex_replace(name, special, R"(\$&)");
      }
      return std::regex{fmt::format("{}", fmt::join(names, "|"))};
    };
    const auto& outermost = std::prev(namesByNumber.end())->second;
    std::vector<std::string> others;
    for (auto it = namesByNumber.begin(); it != std::prev(namesByNumber.end()); ++it) {
      others.insert(others.end(), it->second.begin(), it->second.end());
    }
    return {others.empty() ? std::nullopt : std::optional{exactly(others)}, exactly(outermost)};
  }

  /// Make a vertex detector whose outermost barrel layer encloses the disks.
  ///
  /// The central barrel layers, possibly taken from several DetElements, are
  /// stacked along r and placed between the two endcap sides along z (see
  /// @c makeShellTracker). The shell is the outermost layer of
  /// @c spec.shell.shellBarrel, its other layers join the central barrel (see
  /// @c splitOutermostLayer), and so do the passive volumes of
  /// @c spec.centralBarrelPassives.
  ///
  /// This assumes that only the outermost layer (highest layer number) lies
  /// radially outside the disks, and that all other barrel layers end in z
  /// before the first disk. Otherwise the volumes overlap and the build fails;
  /// such a geometry would need a split by radius instead of by layer number.
  ///
  /// @param builder The Blueprint builder that drives the construction
  /// @param spec    Configuration spec
  /// @param name    Name of the resulting container node
  ///
  /// @returns The vertex blueprint node
  std::shared_ptr<CylinderContainerBlueprintNode> makeShellVertex(ActsPlugins::DD4hep::BlueprintBuilder& builder,
                                                                  const ShellVertexSpec& spec,
                                                                  const std::string& name = "Vertex") {
    const auto& shellPart = spec.shell.shellBarrel;
    const auto [innerLayers, outermostLayer] = splitOutermostLayer(builder, shellPart);

    auto barrel = std::make_shared<CylinderContainerBlueprintNode>(name + "CentralBarrel", AxisR);
    barrel->setAttachmentStrategy(Acts::VolumeAttachmentStrategy::First);
    for (const auto& part : spec.centralBarrel) {
      barrel->addChild(makeGroupedBarrel(builder, part.container, part.filter, spec.shell.barrelAxes, kBarrelEnvelope));
    }
    if (innerLayers.has_value()) {
      barrel->addChild(
          makeGroupedBarrel(builder, shellPart.container, *innerLayers, spec.shell.barrelAxes, kBarrelEnvelope));
    }
    // The stack sorts its children by radius
    for (const auto& passive : spec.centralBarrelPassives) {
      barrel->addChild(makePassivePart(builder, passive));
    }

    auto shell = spec.shell;
    shell.shellBarrel.filter = outermostLayer;
    return makeShellTracker(builder, shell, std::move(barrel), name);
  }

  /// Make the sense wire surfaces of the IDEA drift chamber (DCH_v2 in k4geo,
  /// DriftChamber_o1_v02), one straw surface per drift cell.
  ///
  /// Each cell DetElement holds its sense wire as a tube node "*_swire", but
  /// not as a DetElement of its own. The surface lies on that wire (placement
  /// of the cell times placement of the wire in the cell) and has the wire's
  /// half length; its detector element takes the cell for the cellID. Its
  /// radius is the largest distance from the wire to a corner of its cell: the
  /// cells are nearly square, and a track crossing a cell near a corner passes
  /// the wire at up to that distance, so with half the cell size it would miss
  /// the surface. The layers are hyperboloids (stereo wires), so the cells are
  /// largest at the end plates, where the radius is taken.
  ///
  /// The detector elements are attached to their cell DetElements, as the
  /// BlueprintBuilder does with its elements, which keeps them alive as long as
  /// the geometry.
  ///
  /// @param builder The Blueprint builder that drives the construction
  ///
  /// @returns The sense wire surfaces
  ///
  /// @throws std::invalid_argument if a layer is not a hyperboloid or a cell
  ///         has no sense wire tube
  std::vector<std::shared_ptr<Acts::Surface>>
  makeIDEADriftChamberWires(ActsPlugins::DD4hep::BlueprintBuilder& builder) {
    // DD4hep native lengths are cm, Acts works in mm
    const double toActs = Acts::UnitConstants::cm / dd4hep::cm;
    std::vector<std::shared_ptr<Acts::Surface>> wires;
    for (const auto& [layerName, layer] : requireDetElement(builder, "DCH_v2").children()) {
      const auto* hype = dynamic_cast<const TGeoHype*>(layer.placement().volume().solid().ptr());
      if (hype == nullptr) {
        throw std::invalid_argument(fmt::format("Drift chamber layer '{}' is not a hyperboloid", layerName));
      }
      const auto& cells = layer.children();
      // Inner and outer radius of the layer at the end plates
      const auto radiusAtEndPlate = [&](double radius, double stereoDeg) {
        return std::hypot(radius, hype->GetDz() * std::tan(stereoDeg * std::numbers::pi / 180.));
      };
      const double rIn = radiusAtEndPlate(hype->GetRmin(), hype->GetStIn());
      const double rOut = radiusAtEndPlate(hype->GetRmax(), hype->GetStOut());
      // Circumference at the middle of the layer, 2 pi (rIn + rOut) / 2, shared by its cells
      const double cellWidth = std::numbers::pi * (rIn + rOut) / static_cast<double>(cells.size());
      const double wireRadius = 0.5 * std::hypot(rOut - rIn, cellWidth) * toActs;

      for (const auto& [cellName, cell] : cells) {
        const TGeoVolume* cellVolume = cell.placement().ptr()->GetVolume();
        const TGeoNode* wire = nullptr;
        for (int i = 0; i < cellVolume->GetNdaughters() && wire == nullptr; ++i) {
          if (std::string_view{cellVolume->GetNode(i)->GetName()}.find("_swire") != std::string_view::npos) {
            wire = cellVolume->GetNode(i);
          }
        }
        if (wire == nullptr) {
          throw std::invalid_argument(fmt::format("Drift chamber cell '{}' has no sense wire", cellName));
        }
        TGeoHMatrix wireMatrix = cell.nominal().worldTransformation();
        wireMatrix.Multiply(wire->GetMatrix());
        const auto [bounds, transform, thickness] = ActsPlugins::TGeoSurfaceConverter::lineComponents(
            *wire->GetVolume()->GetShape(), wireMatrix.GetRotationMatrix(), wireMatrix.GetTranslation(), toActs);
        if (bounds == nullptr) {
          throw std::invalid_argument(fmt::format("Sense wire of drift chamber cell '{}' is not a tube", cellName));
        }
        auto element = std::make_shared<ActsPlugins::DD4hepDetectorElement>(
            cell, transform,
            std::make_shared<const Acts::LineBounds>(wireRadius, bounds->get(Acts::LineBounds::eHalfLengthZ)));
        cell.addExtension<ActsPlugins::DD4hepDetectorElementExtension>(
            new dd4hep::rec::StructExtension(ActsPlugins::DD4hepDetectorElementExtension(element)));
        wires.push_back(element->surface().getSharedPtr());
      }
    }
    return wires;
  }

  /// Make the IDEA drift chamber (DCH_v2 in k4geo): one volume, the gas
  /// envelope of the chamber, holding the straw surfaces of all its sense
  /// wires, see @c makeIDEADriftChamberWires.
  ///
  /// The volume is navigated with a TryAll policy, which tests every wire and
  /// is slow with ~56k wires. It is only reliable for straight tracks: the
  /// Gen3 navigator resolves the candidates once, from the straight line at
  /// volume entry, and TryAll never invalidates them, so curved tracks miss
  /// wires once their sagitta reaches the wire radius (about 1 m of path for
  /// p = 10 GeV in 2 T). It is the reference for a faster policy later.
  ///
  /// @param builder The Blueprint builder that drives the construction
  ///
  /// @returns The drift chamber blueprint node
  std::shared_ptr<BlueprintNode> makeIDEADriftChamber(ActsPlugins::DD4hep::BlueprintBuilder& builder) {
    const auto dch = requireDetElement(builder, "DCH_v2");
    auto volume =
        std::make_unique<Acts::TrackingVolume>(builder.backend().passiveVolume(dch), builder.backend().nameOf(dch));
    for (auto& wire : makeIDEADriftChamberWires(builder)) {
      volume->addSurface(std::move(wire));
    }
    auto node = std::make_shared<Acts::StaticBlueprintNode>(std::move(volume));
    node->setNavigationPolicyFactory(std::make_shared<Acts::NavigationPolicyFactory>(
        Acts::NavigationPolicyFactory{}.add<Acts::TryAllNavigationPolicy>(Acts::TryAllNavigationPolicy::Config{})));
    return node;
  }

  /// Make the tracker built from the k4geo VertexComplete_o1_v04 and
  /// SiliconWrapper_o1_v02 detectors: the vertex detector inside the silicon
  /// wrapper, with the drift chamber (DCH_v2) between the silicon wrapper
  /// disks.
  ///
  /// The beampipe and the IDEA preshower are not part of it. Only tested for
  /// IDEA_o1_v04 so far. It can probably also be used for IDEA_o2_v01 and
  /// ALLEGRO_o1_v03/_v04 (not tested), which include the same vertex, silicon
  /// wrapper and drift chamber files; only their sizes differ, which come
  /// from the geometry. Limitations:
  ///  - In ALLEGRO the silicon wrapper has a single layer instead of IDEA's
  ///    double layer; check that the barrel envelope of
  ///    @c IDEASiliconWrapperSpec still fits.
  ///  - ALLEGRO_o2_v01 has a straw tube tracker instead of the drift chamber.
  ///    A builder for it does not exist yet; with @p withDriftChamber false
  ///    the space is only filled by a gap volume.
  ///  - The parts around it are detector specific: ALLEGRO has no preshower,
  ///    and in IDEA_o2_v01 the solenoid sits behind the calorimeter.
  ///
  /// @param builder          The Blueprint builder that drives the construction
  /// @param withDriftChamber Whether the drift chamber sits between the silicon
  ///                         wrapper disks; otherwise a gap volume fills it
  /// @param centralPassives  Detector specific passive elements next to the
  ///                         silicon wrapper disks along z, e.g. the IDEA lead
  ///                         end plates, see @c ShellTrackerSpec::centralPassives
  /// @param name             Name of the resulting container node
  ///
  /// @returns The tracker blueprint node
  std::shared_ptr<CylinderContainerBlueprintNode>
  makeVertexSiliconWrapperTracker(ActsPlugins::DD4hep::BlueprintBuilder& builder, bool withDriftChamber = true,
                                  const std::vector<PassivePart>& centralPassives = {},
                                  const std::string& name = "InnerTrackers") {
    auto tracker = std::make_shared<CylinderContainerBlueprintNode>(name, AxisR);
    tracker->addChild(makeShellVertex(builder, IDEAVertexSpec));
    auto siliconWrapper = IDEASiliconWrapperSpec;
    siliconWrapper.centralPassives = centralPassives;
    tracker->addChild(makeShellTracker(builder, siliconWrapper,
                                       withDriftChamber ? makeIDEADriftChamber(builder) : nullptr, "SiliconWrapper"));
    return tracker;
  }

  /// Navigation policy factory for the passive calo volumes. Each calo volume
  /// holds only a handful of explicitly added surfaces (the polygon barrel
  /// faces, or a single endcap disc). A TryAll policy (portals plus all passive
  /// surfaces) is the simplest robust choice here: with so few surfaces there is
  /// no benefit to a binned SurfaceArray, and TryAll needs no binning
  /// configuration that could be mis-set.
  std::shared_ptr<Acts::NavigationPolicyFactory> makeCaloNavigationPolicyFactory() {
    return std::make_shared<Acts::NavigationPolicyFactory>(
        Acts::NavigationPolicyFactory{}.add<Acts::TryAllNavigationPolicy>(Acts::TryAllNavigationPolicy::Config{}));
  }

  /// Move the calorimeter endcap faces out to |z| = @p minZ if they are closer
  /// to the IP, e.g. where the calorimeter data put them inside a tracking
  /// detector.
  ///
  /// The barrel faces are lengthened by the same amount, so that the gap
  /// between their ends and the endcap discs stays as it was. As the faces are
  /// those of the ActsGeoSvc, all later users see the moved faces.
  ///
  /// @param calo The calorimeter faces to adjust
  /// @param minZ The smallest |z| of the endcap faces
  ///
  /// @throws std::invalid_argument if a barrel face is neither a cylinder nor a
  ///         rectangular plane
  void moveCaloEndcapFaces(IActsGeoSvc::CaloFaceSurfaces& calo, double minZ) {
    if (!calo.endcapPos || !calo.endcapNeg || calo.endcapZ >= minZ) {
      return;
    }
    const double shift = minZ - calo.endcapZ;
    const auto disc = [&](double z) {
      return Acts::Surface::makeShared<Acts::DiscSurface>(Acts::Transform3{Acts::Translation3(0., 0., z)},
                                                          calo.endcapRMin, calo.endcapRMax);
    };
    calo.endcapPos = disc(minZ);
    calo.endcapNeg = disc(-minZ);
    calo.endcapZ = minZ;

    const auto gctx = Acts::GeometryContext::dangerouslyDefaultConstruct();
    const double barrelHalfZ = calo.barrelHalfZ + shift;
    for (auto& face : calo.barrelFaces) {
      const Acts::Transform3& transform = face->localToGlobalTransform(gctx);
      if (const auto* cylinder = dynamic_cast<const Acts::CylinderBounds*>(&face->bounds()); cylinder != nullptr) {
        face = Acts::Surface::makeShared<Acts::CylinderSurface>(transform, cylinder->get(Acts::CylinderBounds::eR),
                                                                barrelHalfZ);
      } else if (const auto* rectangle = dynamic_cast<const Acts::RectangleBounds*>(&face->bounds());
                 rectangle != nullptr) {
        face = Acts::Surface::makeShared<Acts::PlaneSurface>(
            transform, std::make_shared<Acts::RectangleBounds>(rectangle->halfLengthX(), barrelHalfZ));
      } else {
        throw std::invalid_argument("moveCaloEndcapFaces: unexpected calorimeter barrel face");
      }
    }
    calo.barrelHalfZ = barrelHalfZ;
  }

  /// Outer radius shared by the calo barrel and endcap volumes.
  ///
  /// The endcap disc usually reaches further out than the barrel corners, so
  /// sizing the volumes on the barrel alone would cut the disc off at the barrel
  /// circumradius. That truncation matters for tracks crossing the barrel face
  /// close to the barrel/endcap corner: they go on to cross the endcap face at
  /// a radius beyond the barrel corners, and would otherwise leave the world
  /// before the navigator ever sees the disc. Both volumes therefore share the
  /// larger of the two radii, which also keeps the top-level z-stack radially
  /// aligned without gap shells.
  double caloVolumeRMax(const IActsGeoSvc::CaloFaceSurfaces& calo) {
    constexpr double pad = 1_mm;
    return std::max(calo.barrelRMax, calo.endcapRMax) + pad;
  }

  /// Add the calorimeter barrel as a passive static volume to @p parent (the
  /// radial container around the tracker). The volume is a cylinder enclosing
  /// the regular-polygon inner face, with one planar surface per polygon side.
  ///
  /// A barrel of planar surfaces would normally be a Cylinder layer (a
  /// cylindrical layer volume whose modules are binned into a SurfaceArray, as
  /// the tracker barrels are). Here the face is just a few polygon planes, so a
  /// hand-built static volume navigated with a TryAll policy is simpler and
  /// avoids picking a SurfaceArray binning for a non-cylindrical polygon; it is
  /// not a workaround for any missing layer type.
  void addCaloBarrel(BlueprintNode& parent, const IActsGeoSvc::CaloFaceSurfaces& calo) {
    constexpr double pad = 1_mm;
    auto bounds = std::make_shared<Acts::CylinderVolumeBounds>(std::max(0.0, calo.barrelRMin - pad),
                                                               caloVolumeRMax(calo), calo.barrelHalfZ + pad);
    auto vol = std::make_unique<Acts::TrackingVolume>(Acts::Transform3::Identity(), std::move(bounds), "CaloBarrel");
    for (const auto& face : calo.barrelFaces) {
      vol->addSurface(face);
    }
    parent.addStaticVolume(std::move(vol)).setNavigationPolicyFactory(makeCaloNavigationPolicyFactory());
  }

  /// Add one calorimeter endcap disc as a passive static volume to @p parent
  /// (the top-level z container). The volume abuts the central region in z and
  /// extends out beyond the disc face; it shares the central radial extent so
  /// it stacks cleanly along z.
  ///
  /// @param parent    The top-level z container
  /// @param calo      The calorimeter faces
  /// @param positive  Whether to add the endcap at positive or negative z
  /// @param minZInner Smallest |z| at which the volume may start, for a central
  ///                  region reaching beyond the calo barrel volume in z
  void addCaloEndcap(BlueprintNode& parent, const IActsGeoSvc::CaloFaceSurfaces& calo, bool positive,
                     double minZInner = 0.) {
    const auto& disc = positive ? calo.endcapPos : calo.endcapNeg;
    if (!disc) {
      return;
    }
    constexpr double pad = 1_mm;
    // The central region (which holds the calo barrel) reaches barrelHalfZ plus
    // the barrel volume's z-padding. Start the endcap just beyond that so the
    // top-level z-stack sees a small gap rather than an overlap. The endcap
    // disc (at endcapZ, which the surface builder keeps clear of the barrel)
    // then sits comfortably inside the volume.
    const double zInner = std::max(calo.barrelHalfZ + 2 * pad, minZInner);
    const double zOuter = calo.endcapZ + 10_mm; // beyond the disc face
    const double halfZ = std::max(5_mm, (zOuter - zInner) / 2.0);
    const double zc = (zInner + zOuter) / 2.0;

    // Span the full radius (0 .. caloVolumeRMax) so the volume shares the
    // central radial extent and the z-stack does not need radial gap shells,
    // and so the disc itself fits inside its volume.
    auto bounds = std::make_shared<Acts::CylinderVolumeBounds>(0.0, caloVolumeRMax(calo), halfZ);

    Acts::Transform3 transform = Acts::Transform3::Identity();
    transform.translation() = Acts::Vector3{0, 0, positive ? zc : -zc};
    auto vol = std::make_unique<Acts::TrackingVolume>(transform, std::move(bounds),
                                                      positive ? "CaloEndcapPos" : "CaloEndcapNeg");
    vol->addSurface(disc);
    parent.addStaticVolume(std::move(vol)).setNavigationPolicyFactory(makeCaloNavigationPolicyFactory());
  }

  /// Add the single rectangular calorimeter face of a telescope geometry (e.g.
  /// LUXE) as a passive static cuboid volume to @p parent (a cuboid container
  /// stacked along z). The volume is the calorimeter slab's bounding box and
  /// holds one planar surface at its upstream face.
  ///
  /// This is the telescope analogue of @c addCaloBarrel / @c addCaloEndcap: the
  /// cylindrical detectors wrap the tracker with polygon/disc calo volumes,
  /// whereas a telescope simply stacks a cuboid calo volume behind the tracker
  /// layers along the beam (z) axis.
  void addCaloPlanarFace(BlueprintNode& parent, const IActsGeoSvc::CaloFaceSurfaces& calo) {
    if (!calo.planarFace) {
      return;
    }
    constexpr double pad = 1_mm;
    // The parent cuboid container stacks its children along z, which requires
    // every child to share the same transverse (x, y) center. The tracker
    // layers are forced onto the beam axis (x = y = 0, via unsetXYCoG), so the
    // calo volume is centered there too and made wide enough to still enclose
    // the (transversely offset) calo slab. Only the z position follows the
    // slab.
    const double cx = calo.planarVolumeCenter[0];
    const double cy = calo.planarVolumeCenter[1];
    const double cz = calo.planarVolumeCenter[2];
    const double halfX = std::abs(cx) + calo.planarVolumeHalfLen[0] + pad;
    const double halfY = std::abs(cy) + calo.planarVolumeHalfLen[1] + pad;
    const double halfZ = calo.planarVolumeHalfLen[2] + pad;
    auto bounds = std::make_shared<Acts::CuboidVolumeBounds>(halfX, halfY, halfZ);

    Acts::Transform3 transform = Acts::Transform3::Identity();
    transform.translation() = Acts::Vector3{0, 0, cz};
    auto vol = std::make_unique<Acts::TrackingVolume>(transform, std::move(bounds), "CaloFace");
    vol->addSurface(calo.planarFace);
    parent.addStaticVolume(std::move(vol)).setNavigationPolicyFactory(makeCaloNavigationPolicyFactory());
  }
} // namespace

} // namespace Blueprints

namespace MuColl {
namespace MAIA_v0 {
  void populateBlueprint(const std::string& detName, Acts::Blueprint& root,
                         ActsPlugins::DD4hep::BlueprintBuilder& builder, const IActsGeoSvc::CaloFaceSurfaces& calo) {
    // Material receivers for MAIA. See the "Material designation" block in the
    // Blueprints namespace for why only the IP-facing face of each layer is
    // designated. The three barrels differ in whether their innermost layer
    // has to be left out, because that depends on what else sits in the same
    // radial stack:
    //
    // - VertexBarrel is a plain layer stack, so the inner cylinder of its
    //   layer 0 *is* the container's inner cylinder. The container is a child
    //   of a z-stack (Vertex), which merges its children's cylinder faces, so
    //   that layer is skipped. Designating it aborts the construction with
    //   "Material is designated on portal faces that are merged when stacking
    //   child volumes in AxisZ direction".
    // - InnerTrackerBarrel encloses the whole vertex detector
    //   (makeNestedInnerTracker adds it as a radial child), so its layer0
    //   inner cylinder is an interior portal fused with Vertex's outer
    //   cylinder, which designates nothing. It is safe, and designated.
    // - OuterTrackerBarrel gets a gap volume below layer0 (makeRegularTracker),
    //   so its layer0 inner cylinder sits at the sensors, inside the container,
    //   and is designated.
    //
    // Nothing is lost by skipping VertexBarrel's layer 0: its inner cylinder
    // is the same portal as Beampipe.OuterCylinder (shared through every
    // enclosing container), which is designated.
    const auto vertexBarrelMaterial = Blueprints::LayerMaterial{.skipInnermost = std::regex{"layer_0"}};
    const auto innerBarrelMaterial = Blueprints::LayerMaterial{};
    const auto outerBarrelMaterial = Blueprints::LayerMaterial{};
    const auto endcapMaterial = Blueprints::LayerMaterial{};

    // Build the tracker detectors as radial children of the supplied
    // container.
    auto buildTrackers = [&](ContainerBlueprintNode& outer) {
      Blueprints::addCylindricalBeampipe(outer, /*designateMaterial=*/true);

      // NOTE: Need to set rather small padding here for the R-direction,
      // because the innermost two layers are a double layer for which the
      // cylindrical volumes are overlapping otherwise
      auto vertexBarrel = Blueprints::makeGroupedBarrel(builder, "VertexBarrel", std::regex{"layer_\\d"}, "ZYX",
                                                        Blueprints::kTightBarrelEnvelope, vertexBarrelMaterial);
      auto vertex = Blueprints::attachEndcaps(builder, std::move(vertexBarrel), Blueprints::DoubleBarrelLayerVertexSpec,
                                              "Vertex", endcapMaterial);

      auto innerTracker = Blueprints::makeNestedInnerTracker(
          builder, std::move(vertex), Blueprints::NestedInnerTrackerSpec{}, innerBarrelMaterial, endcapMaterial);
      // The inner tracker's outer cylinder is fused with the outer tracker's
      // inner cylinder, which carries no material (it belongs to the gap volume
      // below the first outer-tracker barrel layer), so it is free to receive
      // the material of the services between the two subdetectors.
      outer.addChild(Blueprints::withMaterial(innerTracker, "InnerTracker_Material",
                                              Acts::CylinderVolumeBounds::Face::OuterCylinder));

      auto outerTracker = Blueprints::makeRegularTracker(builder, Blueprints::OuterTrackerSpec, "OuterTracker",
                                                         outerBarrelMaterial, endcapMaterial);
      outer.addChild(Blueprints::withMaterial(outerTracker, "OuterTracker_Material",
                                              Acts::CylinderVolumeBounds::Face::OuterCylinder));

      // In MAIA_v0 the solenoid sits between the outer tracker and the
      // calorimeter (coil at r = 1500..1857 mm, ECAL barrel face at 1857 mm),
      // so every extrapolation to the calorimeter face crosses it. Give it a
      // volume of its own: without one the radial stack stretches the outer
      // tracker across the whole coil and the designation above ends up hard
      // against the calorimeter face, with nothing anywhere near the coil.
      //
      // With the volume in place the two designations bracket the coil --
      // OuterTracker_Material lands at its inner face and Solenoid_Material at
      // its outer face -- so the mapping can spread the coil material over its
      // thickness rather than lumping it at one edge. A single surface inside
      // the coil would be better still; that is the next refinement.
      //
      // Guarded, not unconditional: MuSIC_v2 shares this blueprint but puts
      // its coil at r = 2055 mm, outside its calorimeter (1690..1960 mm),
      // where it is irrelevant for the extrapolation and a volume here would
      // not fit the radial stack at all.
      if (const auto solenoidRMin = Blueprints::findSolenoidInnerRadius(builder);
          !calo.empty() && solenoidRMin.has_value() && *solenoidRMin < calo.barrelRMin) {
        Blueprints::addCylindricalSolenoid(outer, *solenoidRMin, /*designateMaterial=*/true);
      }
    };

    if (calo.empty()) {
      // No calorimeter face: keep the original purely-radial layout.
      auto& outer = root.addCylinderContainer(detName, AxisR);
      buildTrackers(outer);
      return;
    }

    // The calorimeter wraps the tracker: its endcaps reach to small radius at
    // large |z| where the tracker does not extend. This is expressed as a
    // top-level z-stack [calo -endcap | central (tracker + calo barrel) |
    // calo +endcap], with the calo barrel as the outermost radial child of
    // the central region.
    auto& world = root.addCylinderContainer(detName, AxisZ);
    Blueprints::addCaloEndcap(world, calo, /*positive=*/false);
    auto& central = world.addCylinderContainer(detName + "Central", AxisR);
    buildTrackers(central);
    if (!calo.barrelFaces.empty()) {
      Blueprints::addCaloBarrel(central, calo);
    }
    Blueprints::addCaloEndcap(world, calo, /*positive=*/true);
  }
} // namespace MAIA_v0
} // namespace MuColl

namespace FCCee {
namespace ILD_FCCee_v01 {
  void populateBlueprint(const std::string& detName, Acts::Blueprint& root,
                         ActsPlugins::DD4hep::BlueprintBuilder& builder, const IActsGeoSvc::CaloFaceSurfaces& calo) {
    // Build the tracker detectors as radial children of the supplied
    // container.
    auto buildTrackers = [&](ContainerBlueprintNode& outer) {
      Blueprints::addCylindricalBeampipe(outer);

      auto vtxBarrel = Blueprints::makeBarrel(builder, Blueprints::UngroupedDoubleBarrelLayerVertexSpec,
                                              Blueprints::kBarrelEnvelope, Blueprints::doubleLayerKey);
      auto vertex = Blueprints::attachEndcaps(builder, std::move(vtxBarrel),
                                              Blueprints::UngroupedDoubleBarrelLayerVertexSpec, "Vertex");

      auto innerTrackerBarrel = Blueprints::makeBarrel(builder, Blueprints::UngroupedInnerTrackerSpec);
      innerTrackerBarrel->addChild(vertex);

      auto innerTrackerEndcap = Blueprints::attachEndcaps(builder, std::move(innerTrackerBarrel),
                                                          Blueprints::UngroupedInnerTrackerSpec, "InnerTrackerEndcap");
      outer.addChild(innerTrackerEndcap);

      // TODO: this is not yet properly working only part of the SET show up in
      // the exporte .obj geometry. This usually indicates some issues with the
      // AxisDirection, but that would mean that there are different
      // AxisDirections in play for the SET geometry
      auto set =
          Blueprints::makeBarrel(builder, Blueprints::SETSpec, Blueprints::kBarrelEnvelope, Blueprints::doubleLayerKey);
      outer.addChild(set);
    };

    if (calo.empty()) {
      // No calorimeter face: keep the original purely-radial layout.
      auto& outer = root.addCylinderContainer(detName, AxisR);
      buildTrackers(outer);
      return;
    }

    // The calorimeter wraps the tracker, so the top level is a z-stack
    // [calo -endcap | central (tracker + calo barrel) | calo +endcap] (see
    // MAIA_v0 for details).
    auto& world = root.addCylinderContainer(detName, AxisZ);
    Blueprints::addCaloEndcap(world, calo, /*positive=*/false);
    auto& central = world.addCylinderContainer(detName + "Central", AxisR);
    buildTrackers(central);
    if (!calo.barrelFaces.empty()) {
      Blueprints::addCaloBarrel(central, calo);
    }
    Blueprints::addCaloEndcap(world, calo, /*positive=*/true);
  }
} // namespace ILD_FCCee_v01

namespace ILD_FCCee_v02 {
  void populateBlueprint(const std::string& detName, Acts::Blueprint& root,
                         ActsPlugins::DD4hep::BlueprintBuilder& builder, const IActsGeoSvc::CaloFaceSurfaces& calo) {
    // Build the tracker detectors as radial children of the supplied
    // container.
    auto buildTrackers = [&](ContainerBlueprintNode& outer) {
      Blueprints::addCylindricalBeampipe(outer);
      auto vtxBarrel = Blueprints::makeBarrel(builder, Blueprints::UngroupedDoubleBarrelLayerVertexSpec,
                                              Blueprints::kBarrelEnvelope, Blueprints::doubleLayerKey);
      auto vertex = Blueprints::attachEndcaps(builder, std::move(vtxBarrel),
                                              Blueprints::UngroupedDoubleBarrelLayerVertexSpec, "Vertex");

      auto innerTracker =
          Blueprints::makeNestedInnerTracker(builder, std::move(vertex), Blueprints::UngroupedNestedInnerTrackerSpec);
      outer.addChild(innerTracker);

      // TODO: Add SET (see V01 for caveats)
    };

    if (calo.empty()) {
      // No calorimeter face: keep the original purely-radial layout.
      auto& outer = root.addCylinderContainer(detName, AxisR);
      buildTrackers(outer);
      return;
    }

    // The calorimeter wraps the tracker, so the top level is a z-stack
    // [calo -endcap | central (tracker + calo barrel) | calo +endcap] (see
    // MAIA_v0 for details).
    auto& world = root.addCylinderContainer(detName, AxisZ);
    Blueprints::addCaloEndcap(world, calo, /*positive=*/false);
    auto& central = world.addCylinderContainer(detName + "Central", AxisR);
    buildTrackers(central);
    if (!calo.barrelFaces.empty()) {
      Blueprints::addCaloBarrel(central, calo);
    }
    Blueprints::addCaloEndcap(world, calo, /*positive=*/true);
  }
} // namespace ILD_FCCee_v02

namespace CLD_o2_v07 {
  void populateBlueprint(const std::string& detName, Acts::Blueprint& root,
                         ActsPlugins::DD4hep::BlueprintBuilder& builder, const IActsGeoSvc::CaloFaceSurfaces& calo) {
    // Material receivers for CLD, following the scheme of the "Material
    // designation" block in the Blueprints namespace. The full list of
    // receivers, and why the innermost vertex barrel layer gets none of its
    // own, is in doc/material_mapping.md.
    //
    // The vertex barrel is built from sensors, so its layers are matched by
    // their blueprint node name (the makeLayerGrouper label prefixed with the
    // container name) rather than by a DetElement name.
    const auto vertexBarrelMaterial =
        Blueprints::LayerMaterial{.skipInnermost = std::regex{"VertexBarrel\\|VertexBarrel\\|doubleLayer_0"}};
    const auto innerBarrelMaterial = Blueprints::LayerMaterial{};
    const auto outerBarrelMaterial = Blueprints::LayerMaterial{};
    const auto endcapMaterial = Blueprints::LayerMaterial{};

    // Build the tracker detectors as radial children of the supplied
    // container.
    auto buildTrackers = [&](ContainerBlueprintNode& outer) {
      Blueprints::addCylindricalBeampipe(outer, /*designateMaterial=*/true);
      auto vtxBarrel =
          Blueprints::makeBarrel(builder, Blueprints::UngroupedDoubleBarrelLayerVertexSpec, Blueprints::kBarrelEnvelope,
                                 Blueprints::doubleLayerKey, vertexBarrelMaterial);
      auto vertex = Blueprints::attachEndcaps(
          builder, std::move(vtxBarrel), Blueprints::UngroupedDoubleBarrelLayerVertexSpec, "Vertex", endcapMaterial);

      auto innerTracker = Blueprints::makeNestedInnerTracker(
          builder, std::move(vertex), Blueprints::UngroupedNestedInnerTrackerSpec, innerBarrelMaterial, endcapMaterial);
      outer.addChild(Blueprints::withMaterial(innerTracker, "InnerTracker_Material",
                                              Acts::CylinderVolumeBounds::Face::OuterCylinder));

      auto outerTracker = Blueprints::makeRegularTracker(builder, Blueprints::UngroupedOuterTrackerSpec, "OuterTracker",
                                                         outerBarrelMaterial, endcapMaterial);
      outer.addChild(Blueprints::withMaterial(outerTracker, "OuterTracker_Material",
                                              Acts::CylinderVolumeBounds::Face::OuterCylinder));
    };

    if (calo.empty()) {
      // No calorimeter face: keep the original purely-radial layout.
      auto& outer = root.addCylinderContainer(detName, AxisR);
      buildTrackers(outer);
      return;
    }

    // The calorimeter wraps the tracker, so the top level is a z-stack
    // [calo -endcap | central (tracker + calo barrel) | calo +endcap] (see
    // MAIA_v0 for details).
    auto& world = root.addCylinderContainer(detName, AxisZ);
    Blueprints::addCaloEndcap(world, calo, /*positive=*/false);
    auto& central = world.addCylinderContainer(detName + "Central", AxisR);
    buildTrackers(central);
    if (!calo.barrelFaces.empty()) {
      Blueprints::addCaloBarrel(central, calo);
    }
    Blueprints::addCaloEndcap(world, calo, /*positive=*/true);
  }
} // namespace CLD_o2_v07

namespace IDEA_o1_v04 {
  void populateBlueprint(const std::string& detName, Acts::Blueprint& root,
                         ActsPlugins::DD4hep::BlueprintBuilder& builder, IActsGeoSvc::CaloFaceSurfaces& calo) {
    // Build the tracker detectors as radial children of the supplied
    // container.
    auto buildTrackers = [&](ContainerBlueprintNode& outer) {
      // The beampipe reaches down to r = 0, so it cannot share a z-stack with
      // the preshower endcaps and stays outside the preshower shell.
      Blueprints::addCylindricalBeampipe(outer);
      // In IDEA_o1_v04 the solenoid sits between the silicon wrapper and the
      // preshower barrel, and in z between the preshower endcaps. It is a
      // passive volume of the size of its envelope. With First the gap below
      // it goes to the tracker, so that its inner face stays at the coil.
      auto trackersAndSolenoid = std::make_shared<CylinderContainerBlueprintNode>("TrackersAndSolenoid", AxisR);
      trackersAndSolenoid->setAttachmentStrategy(Acts::VolumeAttachmentStrategy::First);
      // The lead end plates (EndPlateAbsorber_o1_v01, |z| = 2350-2354 mm,
      // r = 380-2030 mm) sit behind the outer silicon wrapper disks.
      trackersAndSolenoid->addChild(Blueprints::makeVertexSiliconWrapperTracker(
          builder, true, {{"", "EndPlateAbsorber_negative"}, {"", "EndPlateAbsorber_positive"}}));
      trackersAndSolenoid->addChild(builder.makePassiveElement(Blueprints::requireDetElement(builder, "Solenoid")));
      // The preshower barrel encloses the tracker and the solenoid, with the
      // preshower endcaps on either side of them in z.
      outer.addChild(Blueprints::makeShellTracker(builder, Blueprints::IDEAPreshowerSpec,
                                                  std::move(trackersAndSolenoid), "Preshower"));
    };

    // The preshower endcaps reach |z| = 2506 mm (2508.5 mm with their
    // envelope), beyond the nominal calorimeter endcap face at 2500 mm, as some
    // preshower chambers overlap the dual-readout towers in k4geo. Keep the
    // preshower whole and move the calorimeter faces behind it.
    Blueprints::moveCaloEndcapFaces(calo, 2510_mm);

    if (calo.empty()) {
      // No calorimeter face: keep the purely radial layout.
      auto& outer = root.addCylinderContainer(detName, AxisR);
      buildTrackers(outer);
      return;
    }

    // The calorimeter wraps everything else, so the top level is a z-stack
    // [calo -endcap | central (trackers, solenoid, preshower + calo barrel) |
    // calo +endcap], as for CLD. The preshower endcaps reach |z| = 2508.5 mm,
    // beyond the calo barrel volume, so the calo endcap volumes start only just
    // in front of their discs.
    auto& world = root.addCylinderContainer(detName, AxisZ);
    const double caloEndcapZInner = calo.endcapZ - 1_mm;
    Blueprints::addCaloEndcap(world, calo, /*positive=*/false, caloEndcapZInner);
    auto& central = world.addCylinderContainer(detName + "Central", AxisR);
    buildTrackers(central);
    if (!calo.barrelFaces.empty()) {
      Blueprints::addCaloBarrel(central, calo);
    }
    Blueprints::addCaloEndcap(world, calo, /*positive=*/true, caloEndcapZInner);
  }
} // namespace IDEA_o1_v04
} // namespace FCCee

namespace LUXE {
namespace LUXE_v0 {
  void populateBlueprint(const std::string& detName, Acts::Blueprint& root,
                         ActsPlugins::DD4hep::BlueprintBuilder& builder, const IActsGeoSvc::CaloFaceSurfaces& calo) {
    // LUXE has a telescope-like geometry: the tracker planar layers are
    // stacked along the beam (z) axis, and the electromagnetic calorimeter is
    // a single rectangular slab downstream. Both live in a cuboid container
    // stacked along z (the calo cuboid sits behind the tracker layers).
    auto& tracker = root.addCuboidContainer(detName, AxisZ);
    auto envelope =
        Acts::ExtentEnvelope{}.set(AxisZ, {0.4_mm, 0.4_mm}).set(AxisX, {0.4_mm, 0.4_mm}).set(AxisY, {0.4_mm, 0.4_mm});

    builder.layers()
        .planar()
        .setSensorAxes("XYZ")
        .setLayerFilter("layer\\d")
        .setContainer("Tracker")
        .setEnvelope(envelope)
        .setAttachmentStrategy(Acts::VolumeAttachmentStrategy::Gap)
        // Force the layer volumes onto the beam axis (x = y = 0) so they share
        // a common transverse center with the calo volume for the z-stack.
        .onLayer(Blueprints::unsetXYCoG)
        .addTo(tracker);

    // Insert the ECAL front face as an extrapolation target, if it was built.
    Blueprints::addCaloPlanarFace(tracker, calo);
  }
} // namespace LUXE_v0
} // namespace LUXE
