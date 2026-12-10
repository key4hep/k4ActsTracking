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

#include "ActsGeoSvc.h"
#include "DD4hepBlueprintConstruction.h"
#include "MaterialSurfaces.h"

#include "k4ActsTracking/ActsGaudiLogger.h"

#include <k4FWCore/GaudiChecks.h>

#include <Acts/Definitions/Algebra.hpp>
#include <Acts/Definitions/Units.hpp>
#include <Acts/Geometry/Blueprint.hpp>
#include <Acts/Geometry/BlueprintNode.hpp>
#include <Acts/Geometry/BlueprintOptions.hpp>
#include <Acts/Geometry/ContainerBlueprintNode.hpp>
#include <Acts/Geometry/CylinderVolumeBounds.hpp>
#include <Acts/Geometry/Extent.hpp>
#include <Acts/Geometry/GeometryContext.hpp>
#include <Acts/Geometry/GeometryIdentifier.hpp>
#include <Acts/Geometry/Portal.hpp>
#include <Acts/Geometry/TrackingGeometry.hpp>
#include <Acts/Geometry/TrackingGeometryVisitor.hpp>
#include <Acts/Geometry/TrackingVolume.hpp>
#include <Acts/Geometry/VolumeAttachmentStrategy.hpp>
#include <Acts/MagneticField/ConstantBField.hpp>
#include <Acts/Material/IMaterialDecorator.hpp>
#include <Acts/Material/ProtoSurfaceMaterial.hpp>
#include <Acts/Material/TrackingGeometryMaterial.hpp>
#include <Acts/Surfaces/CylinderSurface.hpp>
#include <Acts/Surfaces/DiscSurface.hpp>
#include <Acts/Surfaces/PlaneSurface.hpp>
#include <Acts/Surfaces/RectangleBounds.hpp>
#include <Acts/Surfaces/Surface.hpp>
#include <Acts/Utilities/AxisDefinitions.hpp>
#include <Acts/Visualization/ObjVisualization3D.hpp>
#include <ActsPlugins/DD4hep/BlueprintBuilder.hpp>
#include <ActsPlugins/DD4hep/DD4hepDetectorElement.hpp>
#include <ActsPlugins/DD4hep/DD4hepFieldAdapter.hpp>
#include <ActsPlugins/Json/TrackingGeometryJsonConverter.hpp>
#include <ActsPlugins/Json/TrackingGeometryMaterialJsonConverter.hpp>
#include <ActsPlugins/Root/RootMaterialDecorator.hpp>

#include <DD4hep/DD4hepUnits.h>
#include <DD4hep/DetElement.h>
#include <DD4hep/DetType.h>
#include <DD4hep/Detector.h>
#include <DD4hep/Shapes.h>
#include <DDRec/DetectorData.h>

#include <GaudiKernel/StatusCode.h>

#include <fmt/format.h>
#include <fmt/ostream.h>
#include <fmt/ranges.h>

#include <array>
#include <cmath>
#include <exception>
#include <filesystem>
#include <numbers>
#include <string>
#include <unordered_set>

template <>
struct fmt::formatter<Acts::GeometryIdentifier> : fmt::ostream_formatter {};

DECLARE_COMPONENT(ActsGeoSvc)

namespace {
/// Applies a material decorator to a blueprint-constructed (Gen3) tracking
/// geometry, and counts the surfaces that end up carrying material.
///
/// @c Acts::Blueprint::construct hands a null decorator to the
/// @c Acts::TrackingGeometry constructor and closes the geometry itself, so
/// the Gen1 closure path that would normally apply a decorator
/// (@c Gen1GeometryClosureVisitor) never runs for a blueprint geometry. This
/// visitor is the Gen3 stand-in: it walks the finished geometry and decorates
/// volumes, portal surfaces and sensitive surfaces by geometry identifier,
/// the same key the map was written with.
///
/// Constructed without a decorator it only counts, which reports how many
/// material receivers the blueprint designated, i.e. the surfaces the mapping
/// step will project material onto.
class MaterialDecorationVisitor : public Acts::TrackingGeometryMutableVisitor {
public:
  explicit MaterialDecorationVisitor(const Acts::IMaterialDecorator* decorator) : m_decorator(decorator) {}

  void visitVolume(Acts::TrackingVolume& volume) override {
    if (m_decorator != nullptr) {
      m_decorator->decorate(volume);
    }
  }

  void visitPortal(Acts::Portal& portal) override { visit(portal.surface()); }

  void visitSurface(Acts::Surface& surface) override { visit(surface); }

  /// Number of distinct surfaces seen. Portals fused between two volumes are
  /// visited once per volume, so they are de-duplicated by address.
  std::size_t nSurfaces() const { return m_seen.size(); }

  /// Number of distinct surfaces carrying material, mapped or proto
  std::size_t nWithMaterial() const { return m_nWithMaterial; }

  /// Of those, the ones still carrying a proto-material placeholder, i.e. the
  /// receivers designated by the blueprint that the loaded map did not fill
  /// in. Everything is proto when no map is loaded.
  std::size_t nProto() const { return m_nProto; }

private:
  void visit(Acts::Surface& surface) {
    if (!m_seen.insert(&surface).second) {
      return;
    }
    if (m_decorator != nullptr) {
      m_decorator->decorate(surface);
    }

    const auto* material = surface.surfaceMaterial();
    if (material == nullptr) {
      return;
    }
    m_nWithMaterial++;
    if (MaterialSurfaces::isProtoMaterial(material)) {
      m_nProto++;
    }
  }

  const Acts::IMaterialDecorator* m_decorator{nullptr};
  std::unordered_set<const Acts::Surface*> m_seen{};
  std::size_t m_nWithMaterial{0};
  std::size_t m_nProto{0};
};

/// Decorator for a map in ACTS' versioned JSON material format, so that it is
/// applied by the same visitor as the ROOT one.
class JsonMaterialDecorator final : public Acts::IMaterialDecorator {
public:
  explicit JsonMaterialDecorator(const std::filesystem::path& mapFile)
      : m_material(Acts::TrackingGeometryMaterialJsonConverter{}.fromFile(mapFile)) {}

  void decorate(Acts::Surface& surface) const override { m_material.apply(surface); }

  void decorate(Acts::TrackingVolume& volume) const override { m_material.apply(volume); }

private:
  Acts::TrackingGeometryMaterial m_material;
};
} // namespace

ActsGeoSvc::ActsGeoSvc(const std::string& name, ISvcLocator* svcLoc) : base_class(name, svcLoc) {
  m_bluePrintPopulationFuncs = {{"MAIA_v0", MuColl::MAIA_v0::populateBlueprint},
                                {"MAIA_v1", MuColl::MAIA_v0::populateBlueprint},
                                {"MuSIC_v2", MuColl::MAIA_v0::populateBlueprint},
                                {"ILD_FCCee_v01", FCCee::ILD_FCCee_v01::populateBlueprint},
                                {"ILD_FCCee_v02", FCCee::ILD_FCCee_v02::populateBlueprint},
                                {"CLD_o2_v07", FCCee::CLD_o2_v07::populateBlueprint},
                                {"CLD_o2_v08", FCCee::CLD_o2_v07::populateBlueprint},
                                {"IDEA_o1_v04", FCCee::IDEA_o1_v04::populateBlueprint},
                                {"LUXE_v0", LUXE::LUXE_v0::populateBlueprint}};
}

StatusCode ActsGeoSvc::initialize() {
  m_geoSvc = Gaudi::svcLocator()->service<IGeoSvc>("GeoSvc");
  K4_GAUDI_CHECK(m_geoSvc);

  m_cellIDEncodingString = m_geoSvc->getDetector()->constantAsString(m_encodingStringConstant.value());
  debug() << "CellID encoding string: " << m_cellIDEncodingString << endmsg;

  if (m_useDD4hepField.value()) {
    // Wrap the real, position-dependent DD4hep field so ACTS sees localized
    // fields (e.g. the LUXE dipole) during propagation/extrapolation, not just
    // the constant value at the origin. Opt-in: collider/barrel clients keep the
    // Acts::ConstantBField below by default.
    info() << "Using the position-dependent DD4hep magnetic field (DD4hepFieldAdapter)." << endmsg;
    m_magneticField = std::make_shared<ActsPlugins::DD4hepFieldAdapter>(m_geoSvc->getDetector()->field());
  } else {
    std::array<double, 3> magneticFieldVector = {0, 0, 0};
    std::array<double, 3> position = {0, 0, 0};
    m_geoSvc->getDetector()->field().magneticField(position.data(), magneticFieldVector.data());
    debug() << fmt::format("Retrieved magnetic field at position {}: {}", position, magneticFieldVector) << endmsg;
    m_magneticField = std::make_shared<Acts::ConstantBField>(
        Acts::Vector3(magneticFieldVector[0] / dd4hep::tesla * Acts::UnitConstants::T,
                      magneticFieldVector[1] / dd4hep::tesla * Acts::UnitConstants::T,
                      magneticFieldVector[2] / dd4hep::tesla * Acts::UnitConstants::T));
  }

  auto gaudiLogger = makeActsGaudiLogger(this);

  info() << fmt::format("Acts::cm: {}, dd4hep::cm: {}", Acts::UnitConstants::cm, dd4hep::cm) << endmsg;

  auto gctxt = Acts::GeometryContext::dangerouslyDefaultConstruct();

  const auto* dd4hepDet = m_geoSvc->getDetector();
  const auto detName = dd4hepDet->header().name();
  info() << fmt::format("Constructing detector with name: {}", dd4hepDet->header().name()) << endmsg;

  BlueprintBuilder builder{
      {.dd4hepDetector = dd4hepDet, .lengthScale = Acts::UnitConstants::cm / dd4hep::cm, .gctx = gctxt},
      gaudiLogger->cloneWithSuffix("|BlpBld")};

  // The calo-face surfaces are inserted into the tracking geometry as passive
  // surfaces of dedicated calo volumes, so they must be built before the
  // blueprint is populated and constructed.
  if (m_buildCaloSurfaces.value()) {
    buildCaloFaceSurfaces();
  }

  using Acts::Blueprint;
  using Acts::BlueprintOptions;
  using namespace Acts::UnitLiterals;
  using enum Acts::AxisDirection;

  Blueprint::Config cfg;
  // Padding around subvolumes of the world volume
  cfg.envelope[AxisZ] = {20_mm, 20_mm};
  cfg.envelope[AxisR] = {0_mm, 20_mm};
  Blueprint root{cfg};

  debug() << fmt::format("Getting Blueprint construction function for detector: {}", detName) << endmsg;
  if (const auto it = m_bluePrintPopulationFuncs.find(detName); it != m_bluePrintPopulationFuncs.end()) {
    auto bluePrintFunc = it->second;
    bluePrintFunc(detName, root, builder, m_caloFaceSurfaces);
  } else {
    error() << fmt::format("Cannot find a Blueprint construction function for detector: {}", detName) << endmsg;
    return StatusCode::FAILURE;
  }

  BlueprintOptions options;

  debug() << "Constructing tracking geometry" << endmsg;
  auto trackingGeo = root.construct(options, gctxt, *gaudiLogger->cloneWithSuffix("|Construct"));

  // Blueprint::construct always passes a null material decorator, so the map
  // has to be applied here, after the fact. Run the visitor unconditionally: it
  // also reports how many surfaces the blueprint designated as material
  // receivers, which is the cheapest check that the designation took effect.
  std::shared_ptr<const Acts::IMaterialDecorator> materialDecorator;
  if (auto sc = makeMaterialDecorator(materialDecorator); sc.isFailure()) {
    return sc;
  }

  MaterialDecorationVisitor materialVisitor{materialDecorator.get()};
  trackingGeo->apply(materialVisitor);
  info() << fmt::format(
                "{} of {} surfaces in the tracking geometry carry material, {} of them a proto-material placeholder.",
                materialVisitor.nWithMaterial(), materialVisitor.nSurfaces(), materialVisitor.nProto())
         << endmsg;
  // Passing MaterialMapFile is an explicit request for the geometry to carry
  // material. If it ends up carrying none, the job would silently reconstruct
  // without the material the user asked for, so that is a failure rather than a
  // warning. Without the property the same states are legitimate: the mapping
  // job itself runs on a geometry that carries only the proto placeholders.
  const bool mapRequested = !m_materialMapFile.value().empty();

  if (materialVisitor.nWithMaterial() == 0) {
    const std::string reason =
        "No surface in the tracking geometry carries material: the blueprint for this detector designates no "
        "material receivers.";
    if (mapRequested) {
      error() << fmt::format("{} The map '{}' therefore has nothing to decorate. Material designation has to be added "
                             "for this detector before a map can be applied to it.",
                             reason, m_materialMapFile.value())
              << endmsg;
      return StatusCode::FAILURE;
    }
    warning() << fmt::format("{} Tracking will not account for scattering or energy loss in passive material.", reason)
              << endmsg;
  } else if (materialVisitor.nProto() == materialVisitor.nWithMaterial()) {
    if (mapRequested) {
      error() << fmt::format(
                     "None of the entries in the material map '{}' matched a surface of this geometry: all {} "
                     "receivers still carry a proto-material placeholder, which contributes no actual material. The "
                     "map is keyed by geometry identifier, which for a Gen3 geometry comes from the blueprint "
                     "traversal order, so this is what a map built against a different geometry looks like.",
                     m_materialMapFile.value(), materialVisitor.nProto())
              << endmsg;
      return StatusCode::FAILURE;
    }
    warning() << "Every material surface still carries a proto-material placeholder, which contributes no actual "
                 "material. Run the material mapping and point the MaterialMapFile property at the resulting map."
              << endmsg;
  } else if (mapRequested && materialVisitor.nProto() > 0) {
    // Partial match. Not fatal -- a receiver the scan never crossed is a thin
    // scan rather than a wrong map -- but it does mean part of the detector is
    // left without material.
    warning() << fmt::format("{} of {} material receivers were not filled by the map '{}' and still carry a "
                             "proto-material placeholder. Those surfaces contribute no material; the scan behind the "
                             "map may be too thin, or may never cross them.",
                             materialVisitor.nProto(), materialVisitor.nWithMaterial(), m_materialMapFile.value())
              << endmsg;
  }

  m_trackingGeo = std::move(trackingGeo);

  std::size_t nSurfaces = 0;
  m_trackingGeo->visitSurfaces([&](const Acts::Surface* surface) {
    // Skip surfaces that are not backed by a DD4hep detector element, such as
    // the passive calorimeter-face surfaces inserted by buildCaloFaceSurfaces.
    const auto* actsDetElemPtr = dynamic_cast<const ActsPlugins::DD4hepDetectorElement*>(surface->surfacePlacement());
    if (actsDetElemPtr == nullptr) {
      return;
    }
    nSurfaces++;
    const auto& detElem = actsDetElemPtr->sourceElement();
    verbose() << fmt::format("Adding Acts surface {} pointing to dd4hep DetElement {}", surface->geometryId(),
                             detElem.volumeID())
              << endmsg;
    const auto& [existing, inserted] = m_cellIDToSurface.emplace(detElem.volumeID(), surface);
    if (!inserted) {
      error() << fmt::format(
                     "The Acts surface {} pointing to dd4hep DetElement with cellID {} is already registered in the "
                     "map for Acts surface {}",
                     surface->geometryId(), detElem.volumeID(), existing->second->geometryId())
              << endmsg;
    }
  });

  info() << fmt::format("Visited {} Surfaces and inserted {} pairs of CellID -> Acts::Surface* into the map.",
                        nSurfaces, m_cellIDToSurface.size())
         << endmsg;
  if (nSurfaces != m_cellIDToSurface.size()) {
    error() << fmt::format("{} Surfaces in the Tracking geometry but only {} distinct CellIDs found.", nSurfaces,
                           m_cellIDToSurface.size());
    return StatusCode::FAILURE;
  }

  if (m_dumpVisualization.value()) {
    info() << "Creating visualization" << endmsg;
    // Adjust the scale here to make it easier to import in blender
    Acts::ObjVisualization3D vis{4, 0.001};
    m_trackingGeo->visualize(vis, gctxt);
    vis.write(m_objDumpFileName.value());
  }

  if (!m_geometryOutputFile.value().empty()) {
    try {
      const Acts::TrackingGeometryJsonConverter converter{Acts::TrackingGeometryJsonConverter::Config::defaultConfig(),
                                                          makeActsGaudiLogger(this)};
      converter.toFile(gctxt, *m_trackingGeo, m_geometryOutputFile.value());
    } catch (const std::exception& e) {
      error() << fmt::format("Could not write the tracking geometry to '{}': {}", m_geometryOutputFile.value(),
                             e.what())
              << endmsg;
      return StatusCode::FAILURE;
    }
    info() << fmt::format("Wrote the tracking geometry to '{}'", m_geometryOutputFile.value()) << endmsg;
  }

  // The calo-face surfaces are the very ones inserted into the calo volumes, so
  // after construction they carry their assigned geometry identifiers. Collect
  // them for the extrapolation aborter to recognise the calo face.
  m_caloSurfaceGeoIds.clear();
  m_caloBarrelSurfaceGeoIds.clear();
  m_caloEndcapSurfaceGeoIds.clear();
  if (m_buildCaloSurfaces.value()) {
    // Every face goes into the combined list; the barrel/endcap lists in
    // addition keep the sections apart, so that a client can tell which section
    // an extrapolation reached (see IActsGeoSvc::caloBarrelSurfaceGeoIds).
    auto collect = [&](const std::shared_ptr<Acts::Surface>& surface,
                       std::vector<Acts::GeometryIdentifier>* section = nullptr) {
      if (surface) {
        m_caloSurfaceGeoIds.push_back(surface->geometryId());
        if (section != nullptr) {
          section->push_back(surface->geometryId());
        }
      }
    };
    for (const auto& face : m_caloFaceSurfaces.barrelFaces) {
      collect(face, &m_caloBarrelSurfaceGeoIds);
    }
    collect(m_caloFaceSurfaces.endcapPos, &m_caloEndcapSurfaceGeoIds);
    collect(m_caloFaceSurfaces.endcapNeg, &m_caloEndcapSurfaceGeoIds);
    collect(m_caloFaceSurfaces.planarFace);
    info() << fmt::format("Collected {} calorimeter-face surface geometry ids ({} barrel, {} endcap).",
                          m_caloSurfaceGeoIds.size(), m_caloBarrelSurfaceGeoIds.size(),
                          m_caloEndcapSurfaceGeoIds.size())
           << endmsg;
  }

  return StatusCode::SUCCESS;
}

StatusCode ActsGeoSvc::makeMaterialDecorator(std::shared_ptr<const Acts::IMaterialDecorator>& decorator) const {
  decorator.reset();
  if (m_materialMapFile.value().empty()) {
    return StatusCode::SUCCESS;
  }

  const std::filesystem::path mapFile{m_materialMapFile.value()};
  if (!std::filesystem::exists(mapFile)) {
    error() << fmt::format("The material map file '{}' does not exist.", mapFile.string()) << endmsg;
    return StatusCode::FAILURE;
  }

  // Both readers parse the whole map in their constructor and throw on anything
  // they do not recognise. Translate that into a message that names the file,
  // since "wrong file passed to MaterialMapFile" is the likely cause.
  try {
    if (mapFile.extension() == ".root") {
      ActsPlugins::RootMaterialDecorator::Config cfg;
      cfg.fileName = mapFile.string();
      decorator = std::make_shared<const ActsPlugins::RootMaterialDecorator>(cfg, Acts::Logging::INFO);
    } else {
      decorator = std::make_shared<const JsonMaterialDecorator>(mapFile);
    }
  } catch (const std::exception& e) {
    error() << fmt::format("Failed to read the material map '{}': {}", mapFile.string(), e.what()) << endmsg;
    return StatusCode::FAILURE;
  }

  info() << fmt::format("Decorating the tracking geometry with the material map from '{}'.", mapFile.string())
         << endmsg;
  return StatusCode::SUCCESS;
}

void ActsGeoSvc::buildCaloFaceSurfaces() {
  using dd4hep::DetType;
  using dd4hep::rec::LayeredCalorimeterData;
  namespace UC = Acts::UnitConstants;

  // LayeredCalorimeterData::extent[] is stored in DD4hep native length units
  // (cm), so convert to ACTS units with the same scale the blueprint uses.
  const double lengthScale = Acts::UnitConstants::cm / dd4hep::cm;

  const auto* dd4hepDet = m_geoSvc->getDetector();

  // Locate the electromagnetic calorimeter sub-detectors purely via DetType
  // flags, so that this works across detector concepts without hard-coding
  // DetElement names. The dimensions themselves come from the standard DDRec
  // LayeredCalorimeterData extension (the same source Pandora uses).
  const auto ecalBarrel =
      dd4hepDet->detectors(DetType::CALORIMETER | DetType::ELECTROMAGNETIC | DetType::BARREL, DetType::FORWARD);
  const auto ecalEndcap = dd4hepDet->detectors(DetType::CALORIMETER | DetType::ELECTROMAGNETIC | DetType::ENDCAP, 0);

  // A calorimeter with barrel and endcap in a single DetElement (the IDEA
  // dual-readout calorimeter, FiberDualReadoutCalo_o1_v01 in k4geo) is found by
  // both searches. Its driver fills extent[] with its own layout instead of the
  // DDRec one: {barrel rmin, barrel rmax, endcap zmin, endcap zmax, endcap rmin,
  // endcap rmax}.
  const bool combinedCalo =
      !ecalBarrel.empty() && !ecalEndcap.empty() && ecalBarrel.front().ptr() == ecalEndcap.front().ptr();

  // --- Pass 1: extract the barrel and endcap dimensions --------------------
  // Surfaces are created in pass 2, after a corner-gap correction that needs
  // both the barrel half-length and the endcap inner-face z.
  bool haveBarrel = false;
  int nSides = 0;
  double apothem = 0.0;
  double barrelHalfZRaw = 0.0;
  double phi0 = 0.0;
  double barrelCircumradius = 0.0;
  double halfWidth = 0.0;

  if (ecalBarrel.empty()) {
    warning() << "No electromagnetic barrel calorimeter found via DetType flags; "
                 "no barrel calo-face surfaces will be built."
              << endmsg;
  } else if (const auto* caloData = ecalBarrel.front().extension<LayeredCalorimeterData>(false); caloData == nullptr) {
    warning() << "ECAL barrel DetElement has no LayeredCalorimeterData extension; "
                 "skipping barrel calo-face surfaces."
              << endmsg;
  } else {
    nSides = caloData->inner_symmetry > 0 ? caloData->inner_symmetry : 0;
    // For a BarrelLayout the calorimeter is centred on z = 0 and extent[] is
    // {rmin, rmax, zmin=0, zmax=half_length}, so the half-length is extent[3].
    // A combined calorimeter's barrel reaches up to the endcap, extent[2].
    apothem = caloData->extent[0] * lengthScale;                           // perpendicular distance to inner face
    barrelHalfZRaw = caloData->extent[combinedCalo ? 2 : 3] * lengthScale; // barrel half-length
    phi0 = caloData->inner_phi0;                                           // azimuth of first inner-face normal
    if (nSides == 0) {
      // No polygon (inner_symmetry 0): a round barrel, whose face is a cylinder
      barrelCircumradius = apothem;
      haveBarrel = true;
    } else if (nSides < 3) {
      warning() << fmt::format("ECAL barrel has unusable inner_symmetry={}; skipping barrel faces.",
                               caloData->inner_symmetry)
                << endmsg;
    } else {
      barrelCircumradius = apothem / std::cos(std::numbers::pi / nSides);
      halfWidth = apothem * std::tan(std::numbers::pi / nSides);
      haveBarrel = true;
    }
  }

  bool haveEndcap = false;
  double rMin = 0.0;
  double rMax = 0.0;
  double zEndcap = 0.0;

  if (ecalEndcap.empty()) {
    warning() << "No electromagnetic endcap calorimeter found via DetType flags; "
                 "no endcap calo-face surfaces will be built."
              << endmsg;
  } else if (const auto* caloData = ecalEndcap.front().extension<LayeredCalorimeterData>(false); caloData == nullptr) {
    warning() << "ECAL endcap DetElement has no LayeredCalorimeterData extension; "
                 "skipping endcap calo-face surfaces."
              << endmsg;
  } else {
    // A combined calorimeter's endcap face reaches from its inner radius
    // extent[4] out to the barrel face (the corner check below closes it).
    rMin = caloData->extent[combinedCalo ? 4 : 0] * lengthScale;
    rMax = combinedCalo ? 0.0 : caloData->extent[1] * lengthScale;
    zEndcap = caloData->extent[2] * lengthScale; // inner-face z (zmin)
    // Guarantee the disc reaches at least the barrel corner radius so there is
    // no gap at the barrel/endcap junction.
    if (combinedCalo) {
      rMax = barrelCircumradius;
    } else if (barrelCircumradius > rMax) {
      warning() << fmt::format("ECAL endcap rMax ({:.1f} mm) is smaller than the barrel circumradius ({:.1f} mm); "
                               "extending the endcap disc to close the hermeticity gap.",
                               rMax / UC::mm, barrelCircumradius / UC::mm)
                << endmsg;
      rMax = barrelCircumradius;
    }
    haveEndcap = true;
  }

  // The ECAL barrel inner face and the endcap inner face meet at a hermetic
  // corner, so the barrel half-length and the endcap z are almost equal. When
  // the calo surfaces are placed in the tracking geometry, the barrel volume
  // and the endcap volume are stacked along z and must not overlap. Shorten the
  // barrel face slightly so the endcap disc sits clearly beyond the barrel
  // (z-)extent; tracks crossing the trimmed corner strip are still caught by the
  // endcap disc.
  constexpr double cornerGap = 5.0 * UC::mm;
  double barrelHalfZ = barrelHalfZRaw;
  if (haveBarrel && haveEndcap && (zEndcap - barrelHalfZRaw) < cornerGap) {
    barrelHalfZ = std::max(0.0, zEndcap - cornerGap);
    info() << fmt::format(
                  "Shortening ECAL barrel face half-length from {:.1f} mm to {:.1f} mm to clear the endcap disc "
                  "at z={:.1f} mm (corner gap {:.1f} mm).",
                  barrelHalfZRaw / UC::mm, barrelHalfZ / UC::mm, zEndcap / UC::mm, cornerGap / UC::mm)
           << endmsg;
  }
  // A polygon barrel face reaches out to its corners, which the endcap disc
  // covers. A round barrel face does not, so let the disc reach the corner gap
  // beyond the barrel radius: tracks passing through the gap between the end
  // of the barrel face and the disc still hit the disc.
  if (haveBarrel && nSides == 0 && haveEndcap) {
    rMax = std::max(rMax, barrelCircumradius + cornerGap);
  }

  // --- Pass 2: build the surfaces ------------------------------------------
  if (haveBarrel && nSides == 0) {
    m_caloFaceSurfaces.barrelFaces.push_back(
        Acts::Surface::makeShared<Acts::CylinderSurface>(Acts::Transform3::Identity(), apothem, barrelHalfZ));
    m_caloFaceSurfaces.barrelRMin = apothem;
    m_caloFaceSurfaces.barrelRMax = apothem;
    m_caloFaceSurfaces.barrelHalfZ = barrelHalfZ;
    info() << fmt::format("Built ECAL barrel calo face: cylinder r={:.1f} mm, halfZ={:.1f} mm", apothem / UC::mm,
                          barrelHalfZ / UC::mm)
           << endmsg;
  } else if (haveBarrel) {
    const double dPhi = 2 * std::numbers::pi / nSides;
    m_caloFaceSurfaces.barrelFaces.reserve(nSides);
    for (int i = 0; i < nSides; ++i) {
      const double phi = phi0 + i * dPhi;
      const double cphi = std::cos(phi);
      const double sphi = std::sin(phi);
      Acts::Vector3 normal{cphi, sphi, 0};     // local z (surface normal, radial)
      Acts::Vector3 localX{-sphi, cphi, 0};    // tangential
      Acts::Vector3 localY{0, 0, 1};           // along global z
      Acts::Vector3 center = apothem * normal; // barrel centred on z = 0

      Acts::Transform3 transform = Acts::Transform3::Identity();
      transform.linear().col(0) = localX;
      transform.linear().col(1) = localY;
      transform.linear().col(2) = normal;
      transform.translation() = center;

      auto bounds = std::make_shared<Acts::RectangleBounds>(halfWidth, barrelHalfZ);
      m_caloFaceSurfaces.barrelFaces.push_back(Acts::Surface::makeShared<Acts::PlaneSurface>(transform, bounds));
    }
    // Bounding cylinder for the barrel calo volume: from the inner face
    // (apothem) out to the polygon corners (circumradius), trimmed half-length.
    m_caloFaceSurfaces.barrelRMin = apothem;
    m_caloFaceSurfaces.barrelRMax = barrelCircumradius;
    m_caloFaceSurfaces.barrelHalfZ = barrelHalfZ;
    info() << fmt::format("Built ECAL barrel calo face: {} planar faces, apothem={:.1f} mm, circumradius={:.1f} mm, "
                          "halfZ={:.1f} mm, phi0={:.4f}",
                          nSides, apothem / UC::mm, barrelCircumradius / UC::mm, barrelHalfZ / UC::mm, phi0)
           << endmsg;
  }

  if (haveEndcap) {
    Acts::Transform3 tPos = Acts::Transform3::Identity();
    tPos.translation() = Acts::Vector3{0, 0, zEndcap};
    Acts::Transform3 tNeg = Acts::Transform3::Identity();
    tNeg.translation() = Acts::Vector3{0, 0, -zEndcap};

    m_caloFaceSurfaces.endcapPos = Acts::Surface::makeShared<Acts::DiscSurface>(tPos, rMin, rMax);
    m_caloFaceSurfaces.endcapNeg = Acts::Surface::makeShared<Acts::DiscSurface>(tNeg, rMin, rMax);

    m_caloFaceSurfaces.endcapRMin = rMin;
    m_caloFaceSurfaces.endcapRMax = rMax;
    m_caloFaceSurfaces.endcapZ = zEndcap;

    info() << fmt::format("Built ECAL endcap calo faces: discs at z=+/-{:.1f} mm, rMin={:.1f} mm, rMax={:.1f} mm",
                          zEndcap / UC::mm, rMin / UC::mm, rMax / UC::mm)
           << endmsg;
  }

  // --- Telescope (LUXE) fallback: a single rectangular calo face -----------
  // Telescope-style detectors have no cylindrical barrel/endcap calorimeter;
  // the ECAL is a single rectangular slab, possibly offset from the beam axis,
  // and carries no LayeredCalorimeterData extension. Only look for it when the
  // cylindrical search above found nothing, and identify it as an EM
  // calorimeter that is neither barrel nor endcap. Its geometry is taken
  // directly from the DetElement's box shape and world placement.
  if (!haveBarrel && !haveEndcap) {
    const auto ecalPlanar =
        dd4hepDet->detectors(DetType::CALORIMETER | DetType::ELECTROMAGNETIC, DetType::BARREL | DetType::ENDCAP);
    if (ecalPlanar.empty()) {
      warning() << "No electromagnetic calorimeter found via DetType flags; no calo-face surfaces will be built."
                << endmsg;
    } else {
      if (ecalPlanar.size() > 1) {
        warning() << fmt::format("Found {} planar EM calorimeters; building a calo face only for the first ({}).",
                                 ecalPlanar.size(), ecalPlanar.front().name())
                  << endmsg;
      }
      buildPlanarCaloFace(ecalPlanar.front(), lengthScale);
    }
  }

  info() << fmt::format("Calo-face surfaces built: {} barrel faces, {} endcap discs, {} planar face",
                        m_caloFaceSurfaces.barrelFaces.size(),
                        (m_caloFaceSurfaces.endcapPos ? 1 : 0) + (m_caloFaceSurfaces.endcapNeg ? 1 : 0),
                        m_caloFaceSurfaces.planarFace ? 1 : 0)
         << endmsg;
}

void ActsGeoSvc::buildPlanarCaloFace(const dd4hep::DetElement& ecal, double lengthScale) {
  namespace UC = Acts::UnitConstants;

  // The calorimeter envelope is a Box; its half-lengths give the transverse
  // (x, y) extent of the face and the z half-length of the enclosing volume.
  const dd4hep::Box box = ecal.solid();
  if (!box.isValid()) {
    warning() << fmt::format("Planar EM calorimeter '{}' has no box-shaped envelope; skipping planar calo face.",
                             ecal.name())
              << endmsg;
    return;
  }
  const double halfX = box.x() * lengthScale;
  const double halfY = box.y() * lengthScale;
  const double halfZ = box.z() * lengthScale;

  // World placement of the calorimeter. The LUXE ECAL slab is axis-aligned, so
  // we take the translation and assume the face normal is along global z (the
  // beam / tracking direction). Warn if the placement carries a rotation.
  // Copy the matrix by value: ecal.nominal() is a temporary handle, so a
  // reference into its worldTransformation() would dangle.
  const TGeoHMatrix world = ecal.nominal().worldTransformation();
  const Double_t* t = world.GetTranslation();
  const Double_t* r = world.GetRotationMatrix();
  const bool axisAligned = std::abs(r[0] - 1) < 1e-6 && std::abs(r[4] - 1) < 1e-6 && std::abs(r[8] - 1) < 1e-6;
  if (!axisAligned) {
    warning() << fmt::format("Planar EM calorimeter '{}' has a rotated placement; the calo face is built assuming a "
                             "z-normal axis-aligned slab and may be misoriented.",
                             ecal.name())
              << endmsg;
  }
  const double cx = t[0] * lengthScale;
  const double cy = t[1] * lengthScale;
  const double cz = t[2] * lengthScale;

  // The inner (upstream) face is the -z side of the slab. Build a rectangular
  // plane there with its normal (local z) along global +z.
  Acts::Transform3 transform = Acts::Transform3::Identity();
  transform.translation() = Acts::Vector3{cx, cy, cz - halfZ};
  auto bounds = std::make_shared<Acts::RectangleBounds>(halfX, halfY);
  m_caloFaceSurfaces.planarFace = Acts::Surface::makeShared<Acts::PlaneSurface>(transform, bounds);

  m_caloFaceSurfaces.planarVolumeCenter = {cx, cy, cz};
  m_caloFaceSurfaces.planarVolumeHalfLen = {halfX, halfY, halfZ};

  info() << fmt::format("Built planar ECAL calo face for '{}': center=({:.1f}, {:.1f}, {:.1f}) mm, "
                        "halfLengths=({:.1f}, {:.1f}, {:.1f}) mm, inner face at z={:.1f} mm",
                        ecal.name(), cx / UC::mm, cy / UC::mm, cz / UC::mm, halfX / UC::mm, halfY / UC::mm,
                        halfZ / UC::mm, (cz - halfZ) / UC::mm)
         << endmsg;
}
