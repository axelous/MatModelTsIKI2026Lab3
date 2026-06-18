#define NOMINMAX

#include <vector>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <ctime>
#include <cstdint>
#include <iostream>
#include <windows.h>

#include "PhysicsEngine.h"
#include "Cloth.h"
#include "NvCloth/Solver.h"
#include "snippetrender/SnippetRender.h"
#include "snippetrender/SnippetCamera.h"

using namespace physx;

#define SAFE_DELETE(obj) { if (obj) { delete obj; obj = nullptr; } }
#define SAFE_RELEASE(obj) { if (obj) { obj->release(); obj = nullptr; } }

// ============================================================
//  Параметры сцены
// ============================================================
namespace Params
{
    constexpr float DT = 1.0f / 60.0f;

    // --- Баннер (горизонтальный, закреплён за два верхних угла) ---
    constexpr float BANNER_W = 5.0f;   // ширина
    constexpr float BANNER_H = 2.0f;   // высота
    constexpr int   BANNER_COLS = 20;   // столбцы (20*8 = 160 вершин)
    constexpr int   BANNER_ROWS = 8;

    // --- Вертикальный флаг (закреплён за левый и правый бока) ---
    constexpr float VFLAG_W = 2.5f;
    constexpr float VFLAG_H = 3.5f;
    constexpr int   VFLAG_COLS = 10;
    constexpr int   VFLAG_ROWS = 14;   // 10*14 = 140 вершин

    // --- Сердечный флаг ---
    constexpr int HEART_COLUMNS = 12;
    constexpr int HEART_ROWS = 12;
    constexpr float HEART_SIZE = 1.5f;

    // --- Ветер ---
    constexpr float WIND_BASE = 7.0f;
    constexpr float WIND_GUST = 4.5f;

    // --- Визуальные параметры опор ---
    constexpr float POLE_R = 0.07f;
}

// ============================================================
//  Типы данных
// ============================================================
struct FlagMesh
{
    std::vector<PxVec3> points;
    std::vector<uint32_t> tris;
    std::vector<float>   invMass;
};

struct FlagObject
{
    Cloth* cloth = nullptr;
    std::vector<uint32_t> tris;
    PxVec3               color;
};

// ============================================================
//  Глобальные объекты
// ============================================================
PhysicsEngine* physicsEngine = nullptr;
Snippets::Camera* camera = nullptr;
nv::cloth::Solver* solver = nullptr;

FlagObject banner;   // горизонтальный баннер
FlagObject sideFlag; // вертикальный (боковой)
FlagObject heartFlag; // сердечный

PxMaterial* matGround = nullptr;
PxMaterial* matPole = nullptr;

float  simTime = 0.0f;
PxVec3 windNow(0.0f, 0.0f, 0.0f);

// ============================================================
//  Утилиты
// ============================================================
static PxVec3 ToVec3(const PxVec4& v) { return PxVec3(v.x, v.y, v.z); }

// Добавляет два треугольника для одной ячейки сетки.
// Порядок вершин: topLeft, bottomLeft, topRight + topRight, bottomLeft, bottomRight
static void AddCell(FlagMesh& m,
    uint32_t tl, uint32_t tr,
    uint32_t bl, uint32_t br)
{
    m.tris.push_back(tl); m.tris.push_back(bl); m.tris.push_back(tr);
    m.tris.push_back(tr); m.tris.push_back(bl); m.tris.push_back(br);
}

static PxRigidStatic* AddBox(const PxVec3& pos, const PxVec3& size, PxMaterial* mat)
{
    PxShape* sh = physicsEngine->CreateBoxShape(size, mat);
    PxRigidStatic* actor = physicsEngine->AddStaticActor(sh, pos, PxQuat(PxIdentity));
    SAFE_RELEASE(sh);
    return actor;
}

// ============================================================
//  Создание мешей
// ============================================================

bool IsInsideHeart(float x, float y)
{
    float a = (x * x + y * y - 1.0f);

    return
        (a * a * a -
            x * x * y * y * y)
        <= 0.0f;
}

// Горизонтальный баннер: верхние два угла закреплены
static FlagMesh MakeBannerMesh(const PxVec3& origin)
{
    FlagMesh m;
    const int C = Params::BANNER_COLS;
    const int R = Params::BANNER_ROWS;

    for (int r = 0; r < R; ++r)
    {
        float v = float(r) / float(R - 1);
        for (int c = 0; c < C; ++c)
        {
            float u = float(c) / float(C - 1);
            PxVec3 p;
            p.x = origin.x + Params::BANNER_W * u;
            p.y = origin.y - Params::BANNER_H * v;
            p.z = origin.z;

            // Лёгкий начальный изгиб по Z чтобы ткань сразу ловила ветер
            p.z += 0.05f * std::sin(u * PxPi);

            bool pinned = (r == 0) && (c == 0 || c == C - 1);
            m.points.push_back(p);
            m.invMass.push_back(pinned ? 0.0f : 1.0f);
        }
    }

    for (int r = 0; r < R - 1; ++r)
        for (int c = 0; c < C - 1; ++c)
        {
            uint32_t tl = r * C + c;
            AddCell(m, tl, tl + 1, tl + C, tl + C + 1);
        }

    return m;
}

// Вертикальный флаг: левый верхний и левый нижний углы закреплены
// (флаг развевается вправо)
static FlagMesh MakeSideFlagMesh(const PxVec3& origin)
{
    FlagMesh m;
    const int C = Params::VFLAG_COLS;
    const int R = Params::VFLAG_ROWS;

    for (int r = 0; r < R; ++r)
    {
        float v = float(r) / float(R - 1);
        for (int c = 0; c < C; ++c)
        {
            float u = float(c) / float(C - 1);
            PxVec3 p;
            p.x = origin.x + Params::VFLAG_W * u;
            p.y = origin.y - Params::VFLAG_H * v;
            p.z = origin.z + 0.04f * std::sin(v * PxPi);

            bool pinned = (c == 0) && (r == 0 || r == R - 1);
            m.points.push_back(p);
            m.invMass.push_back(pinned ? 0.0f : 1.0f);
        }
    }

    for (int r = 0; r < R - 1; ++r)
        for (int c = 0; c < C - 1; ++c)
        {
            uint32_t tl = r * C + c;
            AddCell(m, tl, tl + 1, tl + C, tl + C + 1);
        }

    return m;
}


// Создать сердешко
static FlagMesh MakeHeartMesh(const PxVec3& origin) {

    FlagMesh mesh;

    const int cols = Params::HEART_COLUMNS;
    const int rows = Params::HEART_ROWS;
    const float size = Params::HEART_SIZE;

    std::vector<int> indexMap(cols * rows, -1);

    int leftAnchor = -1;
    int rightAnchor = -1;

    float leftX = 100000.0f;
    float rightX = -100000.0f;
    float highestY = -100000.0f;

    for (int row = 0; row < rows; row++)
    {
        float v =
            static_cast<float>(row) /
            static_cast<float>(rows - 1);

        for (int col = 0; col < cols; col++)
        {
            float u =
                static_cast<float>(col) /
                static_cast<float>(cols - 1);

            float hx = (u - 0.5f) * 2.0f;
            float hy = (0.5f - v) * 2.0f;

            if (!IsInsideHeart(hx, hy))
                continue;

            PxVec3 point;

            point.x = origin.x + hx * size;
            point.y = origin.y + hy * size;
            point.z = origin.z;

            indexMap[row * cols + col] =
                static_cast<int>(mesh.points.size());

            mesh.points.push_back(point);
            mesh.invMass.push_back(1.0f);

            int currentIndex =
                static_cast<int>(mesh.points.size()) - 1;

            // Ищем самые верхние вершины
            if (point.y > highestY - 0.15f)
            {
                if (point.y > highestY)
                {
                    highestY = point.y;
                }

                if (point.x < leftX)
                {
                    leftX = point.x;
                    leftAnchor = currentIndex;
                }

                if (point.x > rightX)
                {
                    rightX = point.x;
                    rightAnchor = currentIndex;
                }
            }
        }
    }

    for (int row = 0; row < rows - 1; row++)
    {
        for (int col = 0; col < cols - 1; col++)
        {
            int a = indexMap[row * cols + col];
            int b = indexMap[row * cols + col + 1];
            int c = indexMap[(row + 1) * cols + col];
            int d = indexMap[(row + 1) * cols + col + 1];

            if (a < 0 || b < 0 || c < 0 || d < 0)
                continue;

            mesh.tris.push_back(a);
            mesh.tris.push_back(c);
            mesh.tris.push_back(b);

            mesh.tris.push_back(b);
            mesh.tris.push_back(c);
            mesh.tris.push_back(d);
        }
    }

    if (leftAnchor >= 0)
    {
        mesh.invMass[leftAnchor] = 0.0f;
    }

    if (rightAnchor >= 0)
    {
        mesh.invMass[rightAnchor] = 0.0f;
    }

    return mesh;
}

// ============================================================
//  Настройка и создание объектов ткани
// ============================================================
static void ConfigureCloth(Cloth* c)
{
    if (!c) return;
    c->SetDamping(PxVec3(0.5f, 0.5f, 0.5f));
    c->SetDragCoefficient(0.2f);
    c->SetLiftCoefficient(0.15f);
    c->Get()->setSolverFrequency(240.0f);
    c->Get()->setTetherConstraintStiffness(1.0f);
}

static void MakeFlag(FlagObject& obj, const FlagMesh& mesh, const PxVec3& color)
{
    obj.cloth = new Cloth(mesh.points, mesh.tris, mesh.invMass);
    obj.tris = mesh.tris;
    obj.color = color;
    ConfigureCloth(obj.cloth);
    if (solver) solver->addCloth(obj.cloth->Get());
}

static void CreateGeometry()
{
    matGround = physicsEngine->GetMaterial(0.7f, 0.6f, 0.1f);
    matPole = physicsEngine->GetMaterial(0.5f, 0.4f, 0.2f);

    physicsEngine->AddGround(PxVec3(0.f, 1.f, 0.f), 0.f, matGround);

    // === Опоры баннера ===
    // Горизонтальная перекладина
    AddBox(PxVec3(-2.5f, 4.2f, 0.f),
        PxVec3(Params::BANNER_W + 0.4f, Params::POLE_R * 2, Params::POLE_R * 2), matPole);
    // Левая вертикаль
    AddBox(PxVec3(-5.0f, 2.1f, 0.f),
        PxVec3(Params::POLE_R * 2, 4.2f, Params::POLE_R * 2), matPole);
    // Правая вертикаль
    AddBox(PxVec3(0.0f, 2.1f, 0.f),
        PxVec3(Params::POLE_R * 2, 4.2f, Params::POLE_R * 2), matPole);

    // === Опора вертикального флага ===
    // Вертикальный шест на левом боку флага
    AddBox(PxVec3(3.5f, 1.75f, -1.5f),
        PxVec3(Params::POLE_R * 2, 3.5f, Params::POLE_R * 2), matPole);

    // Шест сердечка
    AddBox(
        PxVec3(0.0f, 1.8f, 2.0f),
        PxVec3(
            Params::POLE_R * 2,
            3.6f,
            Params::POLE_R * 2
        ),
        matPole
    );

    // Горизонтальная перекладина сердца
    AddBox(
        PxVec3(0.0f, 3.65f, 2.0f),
        PxVec3(
            3.0f,
            Params::POLE_R * 2,
            Params::POLE_R * 2
        ),
        matPole
    );
}

static void CreateFlags()
{
    // Баннер — origin = левый верхний угол
    FlagMesh bm = MakeBannerMesh(PxVec3(-5.0f, 4.2f, 0.0f));
    MakeFlag(banner, bm, PxVec3(-4.0f, 4.0f, 0.0f)); // синий

    // Вертикальный флаг — origin = верхний левый угол (левая сторона — шест)
    FlagMesh sm = MakeSideFlagMesh(PxVec3(3.5f, 3.5f, -1.5f));
    MakeFlag(sideFlag, sm, PxVec3(4.0f, 4.0f, 0.0f)); // красный

    // Сердешко
    FlagMesh hm =
        MakeHeartMesh(
            PxVec3(0.0f, 2.2f, 2.0f)
        );

    MakeFlag(
        heartFlag,
        hm,
        PxVec3(1.0f, 0.15f, 0.2f)
    );

    std::cout << "Banner  vertices: " << bm.points.size() << "\n";
    std::cout << "SideFlag vertices: " << sm.points.size() << "\n";
    std::cout << "Almost-a-heartFlag vertices: " << hm.points.size() << "\n";
}

// ============================================================
//  Симуляция ветра
// ============================================================
static void UpdateWind(float dt)
{
    simTime += dt;

    float speed = Params::WIND_BASE
        + Params::WIND_GUST * (0.5f + 0.5f * std::sin(simTime * 1.5f));

    PxVec3 dir(
        0.3f * std::sin(simTime * 0.7f),
        0.05f * std::sin(simTime * 1.2f),
        0.9f + 0.2f * std::sin(simTime * 0.5f)
    );
    dir.normalize();
    windNow = dir * speed;

    if (banner.cloth)   banner.cloth->SetWindVelocity(windNow);
    if (sideFlag.cloth) sideFlag.cloth->SetWindVelocity(windNow);
    if (heartFlag.cloth)
        heartFlag.cloth->SetWindVelocity(windNow);
}

static void SimulateCloths(float dt)
{
    if (!solver) return;
    solver->beginSimulation(dt);
    for (int i = 0; i < solver->getSimulationChunkCount(); ++i)
        solver->simulateChunk(i);
    solver->endSimulation();
}

// ============================================================
//  Отрисовка
// ============================================================
static void DrawFlag(const FlagObject& obj)
{
    if (!obj.cloth) return;

    nv::cloth::MappedRange<PxVec4> pts = obj.cloth->Get()->getCurrentParticles();

    // -- Поверхность --
    glDisable(GL_LIGHTING);
    glColor3f(obj.color.x, obj.color.y, obj.color.z);
    glBegin(GL_TRIANGLES);
    for (size_t i = 0; i + 2 < obj.tris.size(); i += 3)
    {
        PxVec3 p0 = ToVec3(pts[obj.tris[i]]);
        PxVec3 p1 = ToVec3(pts[obj.tris[i + 1]]);
        PxVec3 p2 = ToVec3(pts[obj.tris[i + 2]]);
        PxVec3 n = (p1 - p0).cross(p2 - p0);
        if (n.magnitudeSquared() > 1e-6f) { n.normalize(); glNormal3f(n.x, n.y, n.z); }
        glVertex3f(p0.x, p0.y, p0.z);
        glVertex3f(p1.x, p1.y, p1.z);
        glVertex3f(p2.x, p2.y, p2.z);
    }
    glEnd();

    // -- Каркас --
    glColor3f(0.0f, 0.0f, 0.0f);
    glLineWidth(1.0f);
    glBegin(GL_LINES);
    for (size_t i = 0; i + 2 < obj.tris.size(); i += 3)
    {
        PxVec3 p0 = ToVec3(pts[obj.tris[i]]);
        PxVec3 p1 = ToVec3(pts[obj.tris[i + 1]]);
        PxVec3 p2 = ToVec3(pts[obj.tris[i + 2]]);
        glVertex3f(p0.x, p0.y, p0.z); glVertex3f(p1.x, p1.y, p1.z);
        glVertex3f(p1.x, p1.y, p1.z); glVertex3f(p2.x, p2.y, p2.z);
        glVertex3f(p2.x, p2.y, p2.z); glVertex3f(p0.x, p0.y, p0.z);
    }
    glEnd();

    // -- Закреплённые вершины --
    glColor3f(1.0f, 0.1f, 0.1f);
    glPointSize(8.0f);
    glBegin(GL_POINTS);
    for (uint32_t i = 0; i < obj.cloth->GetNumParticles(); ++i)
        if (pts[i].w == 0.0f)
        {
            PxVec3 p = ToVec3(pts[i]);
            glVertex3f(p.x, p.y, p.z);
        }
    glEnd();
    glPointSize(1.0f);

    glEnable(GL_LIGHTING);
}

// Стрелка, показывающая текущее направление ветра
static void DrawWindArrow()
{
    PxVec3 origin(-1.5f, 1.5f, 2.0f);
    if (windNow.magnitudeSquared() < 1e-4f) return;

    PxVec3 d = windNow.getNormalized();
    PxVec3 tip = origin + d * 1.6f;

    glDisable(GL_LIGHTING);
    glColor3f(0.5f, 0.2f, 1.0f);
    glLineWidth(3.0f);
    glBegin(GL_LINES);
    glVertex3f(origin.x, origin.y, origin.z);
    glVertex3f(tip.x, tip.y, tip.z);
    glEnd();
    glPointSize(10.0f);
    glBegin(GL_POINTS);
    glVertex3f(tip.x, tip.y, tip.z);
    glEnd();
    glPointSize(1.0f);
    glLineWidth(1.0f);
    glEnable(GL_LIGHTING);
}

// ============================================================
//  Callbacks
// ============================================================
void renderCallback()
{
    const float dt = Params::DT;

    UpdateWind(dt);
    SimulateCloths(dt);
    physicsEngine->Simulate(dt);

    Snippets::startRender(camera);

    std::vector<PxRigidActor*> actors = physicsEngine->GetActors();
    if (!actors.empty())
        Snippets::renderActors(actors.data(), PxU32(actors.size()), true);

    DrawFlag(banner);
    DrawFlag(sideFlag);
    DrawFlag(heartFlag);
    DrawWindArrow();

    Snippets::finishRender();
}

void keyPressedCallback(unsigned char key, const PxTransform&)
{
    (void)key;
}

void exitCallback()
{
    auto removeFlag = [](FlagObject& obj)
        {
            if (solver && obj.cloth) solver->removeCloth(obj.cloth->Get());
            SAFE_DELETE(obj.cloth);
        };

    removeFlag(banner);
    removeFlag(sideFlag);
    removeFlag(heartFlag);

    if (solver) { NV_CLOTH_DELETE(solver); solver = nullptr; }

    SAFE_DELETE(camera);
    SAFE_DELETE(physicsEngine);
}

void BuildScene()
{
    solver = physicsEngine->GetClothFactory()->createSolver();
    CreateGeometry();
    CreateFlags();
}

// ============================================================
//  main
// ============================================================
int main()
{
    std::srand(unsigned(std::time(nullptr)));
    std::setlocale(LC_ALL, "Russian");

    camera = new Snippets::Camera(
        PxVec3(0.0f, 2.8f, 10.0f),
        PxVec3(0.0f, -0.1f, -1.0f)
    );

    Snippets::setupDefault(
        "Lab3 - NvCloth Flag Simulation",
        camera,
        keyPressedCallback,
        renderCallback,
        exitCallback
    );

    physicsEngine = new PhysicsEngine();
    BuildScene();

    std::cout << "Controls: WASD + mouse (Snippets camera)\n";
    std::cout << "Red dots  = pinned vertices\n";
    std::cout << "Purple arrow = current wind direction\n";

    glutMainLoop();
    return 0;
}