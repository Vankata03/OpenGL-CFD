#include "Renderer3D.h"

#include "GpuFluidSolver3D.h"

Renderer3D::Renderer3D()
{
    InitRenderData();
    CreateShaders();
}

Renderer3D::~Renderer3D()
{
    glDeleteVertexArrays(1, &m_QuadVAO);
    glDeleteBuffers(1, &m_QuadVBO);
    glDeleteProgram(m_SliceShader.ID);
}

void Renderer3D::DrawSlice(const GpuFluidSolver3D& solver)
{
    const GLboolean depthTestEnabled = glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);

    m_SliceShader.use();

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_3D, solver.GetDyeTexture());
    m_SliceShader.setInt("dyeTexture", 0);

    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_3D, solver.GetPressureTexture());
    m_SliceShader.setInt("pressureTexture", 1);

    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_3D, solver.GetSolidMaskTexture());
    m_SliceShader.setInt("solidMaskTexture", 2);

    m_SliceShader.setInt("displayMode", static_cast<int>(m_DisplayMode));
    m_SliceShader.setInt("sliceAxis", m_SliceAxis);
    m_SliceShader.setFloat("sliceOffset", m_SliceOffset);
    m_SliceShader.setFloat("intensity", m_Intensity);

    glBindVertexArray(m_QuadVAO);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);

    if (depthTestEnabled) {
        glEnable(GL_DEPTH_TEST);
    } else {
        glDisable(GL_DEPTH_TEST);
    }
}

void Renderer3D::InitRenderData()
{
    float quadVertices[] = {
        // positions   // texCoords
        -1.0f,  1.0f,  0.0f, 1.0f,
        -1.0f, -1.0f,  0.0f, 0.0f,
         1.0f, -1.0f,  1.0f, 0.0f,

        -1.0f,  1.0f,  0.0f, 1.0f,
         1.0f, -1.0f,  1.0f, 0.0f,
         1.0f,  1.0f,  1.0f, 1.0f
    };

    glGenVertexArrays(1, &m_QuadVAO);
    glGenBuffers(1, &m_QuadVBO);

    glBindVertexArray(m_QuadVAO);

    glBindBuffer(GL_ARRAY_BUFFER, m_QuadVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVertices), quadVertices, GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);

    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void Renderer3D::CreateShaders()
{
    m_SliceShader.Load("src/Shaders/slice3d.vert", "src/Shaders/slice3d.frag");
}
