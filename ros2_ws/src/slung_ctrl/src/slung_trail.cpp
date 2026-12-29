// Codex-generated: trajectory overlay in the Gazebo operator's render scene.
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include <QEvent>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QString>

#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/Plugin.hh>
#include <gz/math/Color.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/Marker.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/transport/Node.hh>

namespace slung
{
namespace
{
using Point = gz::math::Vector3d;
using Color = gz::math::Color;

constexpr char kAircraftTopic[] = "/model/x500_mono_cam_down/pose";
constexpr char kBallTopic[] = "/model/payload_ball/pose";
constexpr char kPreviewTopic[] = "/uav/visualization/eight";
constexpr double kSampleInterval = 1.0 / 30.0;
constexpr double kTrailWindow = 40.0;  // Gazebo simulation seconds
// The console sends preview updates every 0.2 s of simulated time.
constexpr double kPreviewTimeout = 0.75;
constexpr double kPoseAlignmentTolerance = 0.20;
constexpr double kLongestSegmentGap = 0.25;
constexpr std::size_t kShadeCount = 64;
constexpr double kTrailDiameterM = 0.08;
constexpr double kTrailOpacity = 0.25;

struct Sample
{
  double time;
  Point point;
};

struct Preview
{
  QString id;
  Sample aircraft;
  std::vector<Point> reference;
};

Sample WorldSample(const gz::msgs::Pose &msg)
{
  const auto &stamp = msg.header().stamp();
  const auto &point = msg.position();
  return {static_cast<double>(stamp.sec()) + 1e-9 * stamp.nsec(),
    Point(point.x(), point.y(), point.z())};
}

// The Offboard console uses home-relative north, east, up; Gazebo uses east, north, up.
Point FromNeu(const QJsonValue &value)
{
  const auto p = value.toArray();
  return {p.at(1).toDouble(NAN), p.at(0).toDouble(NAN), p.at(2).toDouble(NAN)};
}

Color TrailColor(double fraction)
{
  const std::array<Color, 5> stops{{
    {0.11f, 0.35f, 0.92f, 1.0f}, {0.10f, 0.70f, 0.87f, 1.0f},
    {0.98f, 0.86f, 0.20f, 1.0f}, {1.00f, 0.43f, 0.10f, 1.0f},
    {0.96f, 0.09f, 0.13f, 1.0f},
  }};
  const double index = fraction * (stops.size() - 1);
  const auto low = std::min(static_cast<std::size_t>(index), stops.size() - 2);
  const double u = index - low;
  const auto &a = stops[low];
  const auto &b = stops[low + 1];
  return {static_cast<float>(a.R() + u * (b.R() - a.R())),
    static_cast<float>(a.G() + u * (b.G() - a.G())),
    static_cast<float>(a.B() + u * (b.B() - a.B())), 1.0f};
}

// Six sides keep the round trail lightweight. Each ring is shared by adjacent segments.
constexpr std::array<std::array<double, 2>, 6> kTubeProfile{{
  {1, 0}, {0.5, 0.8660254037844386}, {-0.5, 0.8660254037844386},
  {-1, 0}, {-0.5, -0.8660254037844386}, {0.5, -0.8660254037844386},
}};
using Ring = std::array<Point, kTubeProfile.size()>;

Ring TubeRing(const Point &center, const Point &direction)
{
  const Point axis = direction.Length() > 1e-8 ? direction.Normalized() : Point::UnitX;
  const Point up = std::abs(axis.Z()) < 0.95 ? Point::UnitZ : Point::UnitY;
  const Point side = up.Cross(axis).Normalized() * (kTrailDiameterM / 2.0);
  const Point vertical = axis.Cross(side);
  Ring ring;
  for (std::size_t i = 0; i < ring.size(); ++i)
    ring[i] = center + side * kTubeProfile[i][0] + vertical * kTubeProfile[i][1];
  return ring;
}

void AddTubeSegment(gz::rendering::Marker &marker, const Ring &from, const Ring &to,
  double clip)
{
  for (std::size_t i = 0; i < from.size(); ++i)
  {
    const std::size_t next = (i + 1) % from.size();
    const Point a = from[i] + (to[i] - from[i]) * clip;
    const Point b = from[next] + (to[next] - from[next]) * clip;
    for (const Point &point : {a, b, to[i], b, to[next], to[i]})
      marker.AddPoint(point, Color::White);
  }
}

bool Joined(const Sample &from, const Sample &to)
{
  const double dt = to.time - from.time;
  return dt > 0 && dt <= kLongestSegmentGap;
}

struct Overlay
{
  gz::rendering::VisualPtr visual;
  gz::rendering::MarkerPtr marker;
};
}  // namespace

class SlungTrail : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(bool showTrail READ ShowTrail WRITE SetShowTrail NOTIFY ShowTrailChanged)

public:
  void LoadConfig(const tinyxml2::XMLElement *) override
  {
    this->title = "Trajectory display";
    auto *window = gz::gui::App()->findChild<gz::gui::MainWindow *>();
    if (!window)
      return;

    node_.Subscribe(kAircraftTopic, &SlungTrail::OnAircraft, this);
    node_.Subscribe(kBallTopic, &SlungTrail::OnBall, this);
    node_.Subscribe(kPreviewTopic, &SlungTrail::OnPreview, this);
    window->installEventFilter(this);
  }

  bool ShowTrail() const { return showTrail_.load(); }

  void SetShowTrail(bool value)
  {
    if (showTrail_.exchange(value) != value)
      emit ShowTrailChanged();
  }

  Q_INVOKABLE void ClearTrail()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    trail_.clear();
    trailDirty_ = true;
  }

signals:
  void ShowTrailChanged();

protected:
  bool eventFilter(QObject *object, QEvent *event) override
  {
    if (event->type() == gz::gui::events::Render::kType)
      Render();
    return QObject::eventFilter(object, event);
  }

private:
  void OnAircraft(const gz::msgs::Pose &msg)
  {
    const auto sample = WorldSample(msg);
    if (!sample.point.IsFinite())
      return;

    std::lock_guard<std::mutex> lock(mutex_);
    if (!aircraft_.empty() && sample.time < aircraft_.back().time)
      aircraft_.clear();
    if (aircraft_.empty() || sample.time - aircraft_.back().time >= kSampleInterval)
      aircraft_.push_back(sample);
    while (!aircraft_.empty() && sample.time - aircraft_.front().time > 2.0)
      aircraft_.pop_front();
  }

  void OnBall(const gz::msgs::Pose &msg)
  {
    const auto sample = WorldSample(msg);
    if (!sample.point.IsFinite())
      return;

    std::lock_guard<std::mutex> lock(mutex_);
    if (sample.time < ballTime_)
    {
      activeRunId_.clear();
      previewTime_ = -1;
      pending_.reset();
      runId_.clear();
      reference_.clear();
      trail_.clear();
      referenceDirty_ = trailDirty_ = true;
    }
    ballTime_ = sample.time;
    if (!trail_.empty() && sample.time - trail_.back().time < kSampleInterval)
      return;

    trail_.push_back(sample);
    // Keep one sample before the cutoff so the oldest segment can be clipped.
    while (trail_.size() > 1 && sample.time - trail_[1].time >= kTrailWindow)
      trail_.pop_front();
    trailDirty_ = true;
  }

  void OnPreview(const gz::msgs::StringMsg &msg)
  {
    const auto data = QJsonDocument::fromJson(QByteArray::fromStdString(msg.data())).object();
    const auto id = data.value("id").toString();
    const double stamp = data.value("stamp").toDouble(-1);
    if (id.isEmpty() || !std::isfinite(stamp) || stamp < 0)
      return;

    std::lock_guard<std::mutex> lock(mutex_);
    if (ballTime_ >= 0 &&
        (stamp - ballTime_ > kPoseAlignmentTolerance || ballTime_ - stamp > kPreviewTimeout))
      return;

    previewTime_ = stamp;
    if (!data.value("active").toBool())
    {
      activeRunId_.clear();
      pending_.reset();
      return;
    }
    activeRunId_ = id;
    if (id == runId_)
    {
      pending_.reset();
      return;
    }

    const Sample aircraft{data.value("pose_time").toDouble(-1), FromNeu(data.value("vehicle_neu"))};
    if (!std::isfinite(aircraft.time) || aircraft.time < 0 || !aircraft.point.IsFinite())
      return;

    Preview preview{id, aircraft, {}};
    const auto points = data.value("points").toArray();
    if (points.size() < 2)
      return;
    for (const auto point : points)
    {
      const auto p = FromNeu(point);
      if (!p.IsFinite())
        return;
      preview.reference.push_back(p);
    }
    pending_ = std::move(preview);
  }

  void AlignReference()
  {
    if (!pending_ || pending_->id != activeRunId_ || aircraft_.empty())
      return;

    const auto &preview = *pending_;
    const auto closest = std::min_element(aircraft_.begin(), aircraft_.end(),
      [&preview](const Sample &a, const Sample &b) {
        return std::abs(a.time - preview.aircraft.time) < std::abs(b.time - preview.aircraft.time);
      });
    if (std::abs(closest->time - preview.aircraft.time) > kPoseAlignmentTolerance)
      return;

    const Point offset = closest->point - preview.aircraft.point;
    reference_ = preview.reference;
    for (auto &point : reference_)
      point += offset;
    runId_ = preview.id;
    pending_.reset();
    referenceDirty_ = true;
  }

  Overlay CreateOverlay(gz::rendering::MarkerType type, const Color &color, double opacity)
  {
    auto visual = scene_->CreateVisual();
    auto marker = scene_->CreateMarker();
    marker->SetType(type);
    auto material = scene_->CreateMaterial();
    material->SetDiffuse(color);
    material->SetAmbient(color);
    material->SetEmissive(color);
    material->SetLightingEnabled(false);
    material->SetCastShadows(false);
    material->SetTransparency(1.0 - opacity);
    marker->SetMaterial(material, true);
    scene_->DestroyMaterial(material);
    visual->AddGeometry(marker);
    visual->SetVisibilityFlags(GZ_VISIBILITY_GUI & ~GZ_VISIBILITY_SELECTABLE);
    visual->SetVisible(false);
    scene_->RootVisual()->AddChild(visual);
    return {visual, marker};
  }

  void DrawReference()
  {
    auto &line = referenceLine_;
    line.marker->ClearPoints();
    for (std::size_t i = 1; i < reference_.size(); ++i)
    {
      const auto &from = reference_[i - 1];
      line.marker->AddPoint(from, Color::White);
      line.marker->AddPoint(from + (reference_[i] - from) * 0.66, Color::White);
    }
  }

  bool ReferenceVisible() const
  {
    return ShowTrail() && !activeRunId_.isEmpty() && activeRunId_ == runId_ &&
      reference_.size() > 1 && ballTime_ >= 0 && ballTime_ - previewTime_ <= kPreviewTimeout;
  }

  void DrawTrail()
  {
    std::array<bool, kShadeCount> hasPoints{};
    for (const auto &tube : trailTubes_)
      tube.marker->ClearPoints();

    if (trail_.size() > 1)
    {
      const double now = trail_.back().time;
      const double oldest = now - kTrailWindow;
      std::vector<Ring> rings;
      rings.reserve(trail_.size());
      for (std::size_t i = 0; i < trail_.size(); ++i)
      {
        const auto &sample = trail_[i];
        const auto &before = i > 0 && Joined(trail_[i - 1], sample) ? trail_[i - 1] : sample;
        const auto &after = i + 1 < trail_.size() && Joined(sample, trail_[i + 1]) ?
          trail_[i + 1] : sample;
        rings.push_back(TubeRing(sample.point, after.point - before.point));
      }

      for (std::size_t i = 1; i < trail_.size(); ++i)
      {
        const auto &from = trail_[i - 1];
        const auto &to = trail_[i];
        const double dt = to.time - from.time;
        if (to.time <= oldest || !Joined(from, to) || from.point.Distance(to.point) < 1e-8)
          continue;

        const double time = std::max(from.time, oldest);
        const double age = (now - (time + to.time) * 0.5) / kTrailWindow;
        const auto shade = static_cast<std::size_t>(
          std::lround(std::clamp(1.0 - age, 0.0, 1.0) * (kShadeCount - 1)));
        AddTubeSegment(*trailTubes_[shade].marker, rings[i - 1], rings[i], (time - from.time) / dt);
        hasPoints[shade] = true;
      }
    }

    for (std::size_t i = 0; i < kShadeCount; ++i)
      trailTubes_[i].visual->SetVisible(hasPoints[i]);
  }

  void Render()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    AlignReference();
    if (!ShowTrail())
    {
      if (displayed_)
      {
        referenceLine_.visual->SetVisible(false);
        for (const auto &tube : trailTubes_)
          tube.visual->SetVisible(false);
        displayed_ = false;
      }
      return;
    }

    if (!scene_)
    {
      auto scene = gz::rendering::sceneFromFirstRenderEngine();
      if (!scene || !scene->IsInitialized())
        return;
      // Only accept the scene with the operator camera, even if a sensor scene is present.
      for (unsigned int i = 0; i < scene->NodeCount(); ++i)
      {
        const auto camera = std::dynamic_pointer_cast<gz::rendering::Camera>(scene->NodeByIndex(i));
        if (camera && camera->HasUserData("user-camera"))
        {
          const auto user = camera->UserData("user-camera");
          if (const auto *flag = std::get_if<bool>(&user); flag && *flag)
          {
            scene_ = scene;
            break;
          }
        }
      }
      if (!scene_)
        return;

      referenceLine_ = CreateOverlay(gz::rendering::MT_LINE_LIST,
        {0.64f, 0.66f, 0.69f, 1.0f}, 1.0);
      for (std::size_t i = 0; i < kShadeCount; ++i)
        trailTubes_[i] = CreateOverlay(gz::rendering::MT_TRIANGLE_LIST,
          TrailColor(static_cast<double>(i) / (kShadeCount - 1)), kTrailOpacity);
    }

    if (referenceDirty_ || !displayed_)
    {
      DrawReference();
      referenceDirty_ = false;
    }
    referenceLine_.visual->SetVisible(ReferenceVisible());
    if (trailDirty_ || !displayed_)
    {
      DrawTrail();
      trailDirty_ = false;
    }
    displayed_ = true;
  }

  std::mutex mutex_;
  std::atomic<bool> showTrail_{false};
  bool displayed_{false};
  double ballTime_{-1};
  double previewTime_{-1};
  QString activeRunId_;
  bool trailDirty_{false};
  bool referenceDirty_{false};
  QString runId_;
  std::optional<Preview> pending_;
  std::deque<Sample> aircraft_;
  std::deque<Sample> trail_;
  std::vector<Point> reference_;
  gz::rendering::ScenePtr scene_;
  Overlay referenceLine_;
  std::array<Overlay, kShadeCount> trailTubes_;
  gz::transport::Node node_;
};
}  // namespace slung

GZ_ADD_PLUGIN(slung::SlungTrail, gz::gui::Plugin)

#include "slung_trail.moc"
