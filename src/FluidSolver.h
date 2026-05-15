#pragma once

#include <vector>

class FluidSolver {
public:
    struct Diagnostics {
        float maxDivergence = 0.0f;
        float averageDivergence = 0.0f;
        float cfl = 0.0f;
        float pressureResidual = 0.0f;
    };

    FluidSolver(int width, int height);
    ~FluidSolver();

    void Step(float deltaTime);

    // Getters for Renderer
    int GetWidth() const { return m_Width; }
    int GetHeight() const { return m_Height; }
    const std::vector<float>& GetVelocityX() const { return m_VelocityX; }
    const std::vector<float>& GetVelocityY() const { return m_VelocityY; }
    const std::vector<float>& GetPressure() const { return m_Pressure; }
    const std::vector<float>& GetSolidMask() const { return m_SolidMask; }
    const std::vector<float>& GetDyeDensity() const { return m_DyeDensity; }
    float GetCellSizeX() const { return m_CellSizeX; }
    float GetCellSizeY() const { return m_CellSizeY; }
    const Diagnostics& GetDiagnostics() const { return m_Diagnostics; }

    // Configuration
    void SetViscosity(float viscosity) { m_Viscosity = viscosity; }
    void SetDiffusion(float diffusion) { m_Diffusion = diffusion; }
    void SetInflowVelocity(float velocity) { m_InflowVelocity = velocity; }
    void InitObstacle();
    void SetObstacleMask(const std::vector<float>& mask);

    // Simulation Parameters public for UI
    float m_Viscosity = 0.000133f;
    float m_Diffusion = 0.0f;
    float m_InflowVelocity = 1.6f;
    float m_DyeDecay = 0.01f;

    bool m_FrontalSource = false;

    int m_Iterations = 40;


private:
    void Advect(int boundaryType, std::vector<float>& dest, const std::vector<float>& source, const std::vector<float>& velocityX, const std::vector<float>& velocityY, float deltaTime);
    void Diffuse(int boundaryType, std::vector<float>& x, const std::vector<float>& xPrev, float diffusionRate, float deltaTime);
    void Project(std::vector<float>& velocityX, std::vector<float>& velocityY, std::vector<float>& pressure, std::vector<float>& divergence);

    // boundaryType: 0 = scalars, 1 = velocityX (horizontal), 2 = velocityY (vertical)
    void SetBoundaries(int boundaryType, std::vector<float>& x);
    void UpdateDiagnostics(float deltaTime);
    float CalculatePressureResidual(const std::vector<float>& pressure, const std::vector<float>& divergence) const;

    // Helper for linear array access
    int GetIndex(int x, int y) const;

    void ApplyInflow();


private:
    int m_Width;
    int m_Height;
    int m_Size; // m_Width * m_Height
    float m_DomainWidth;
    float m_DomainHeight;
    float m_CellSizeX;
    float m_CellSizeY;
    Diagnostics m_Diagnostics;

    // Fluid Fields (Current and Previous)
    std::vector<float> m_VelocityX, m_VelocityXPrev;
    std::vector<float> m_VelocityY, m_VelocityYPrev;
    std::vector<float> m_Pressure, m_Divergence;
    std::vector<float> m_DyeDensity, m_DyeDensityPrev;
    std::vector<float> m_SolidMask;
};
