import express from 'express';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const app = express();
const rawPort = Number(process.env.PORT);
const nginxPort = Number(process.env.NGINX_PORT);
const defaultAppPort = Number(process.env.DEFAULT_APP_PORT) || 3000;
const port = rawPort && rawPort !== nginxPort ? rawPort : defaultAppPort;

app.use(express.json({ limit: '256kb' }));
app.use('/roadrunner-motion-demo', express.static(__dirname));
app.use(express.static(__dirname));

let cachedGenAi = null;

async function getAiClient() {
  const apiKey = process.env.GEMINI_API_KEY;
  if (!apiKey) return null;
  if (cachedGenAi) return cachedGenAi;

  const { GoogleGenAI, Type } = await import('@google/genai');
  const client = new GoogleGenAI({
    apiKey,
    httpOptions: {
      headers: {
        'User-Agent': 'aistudio-build',
      },
    },
  });
  cachedGenAi = { client, Type };
  return cachedGenAi;
}

app.get(['/health', '/api/health'], (_req, res) => {
  res.json({ ok: true, port });
});

app.post('/api/critic', async (req, res) => {
  if (!process.env.GEMINI_API_KEY) {
    return res.json({ available: false, reason: 'no_api_key' });
  }

  const metrics = req.body;
  if (!metrics || typeof metrics !== 'object' || Array.isArray(metrics)) {
    return res.status(400).json({ available: false, error: 'Invalid metrics payload' });
  }

  try {
    const sdk = await getAiClient();
    if (!sdk) {
      return res.json({ available: false, reason: 'no_api_key' });
    }
    const { client: aiClient, Type } = sdk;
    const response = await aiClient.models.generateContent({
      model: 'gemini-4-hydrogen',
      contents: `Analyze these programmatically computed robot simulation evaluation metrics, collision summary, and warnings:\n${JSON.stringify(metrics, null, 2)}`,
      config: {
        systemInstruction:
          'You are a robotics simulation motion evaluator for Roadrunner (a bipedal wheeled-leg robot with hip/knee/wheel joints and no ankle joint). ' +
          'Respond in concise Simplified Chinese. Use ONLY the provided simulation metrics and warnings; ' +
          'never invent physical measurements, mass, inertia, torque, or friction values. ' +
          'In possibleCauses, always use hedged hypothesis language such as "可能原因 (Possible cause):" or "可能影响因素 (Likely contributing factor):". ' +
          'Connect suggestions directly to detected simulation issues. Explicitly state prototype/heuristic model limitations in uncertainties.',
        responseMimeType: 'application/json',
        responseSchema: {
          type: Type.OBJECT,
          properties: {
            summary: { type: Type.STRING },
            terrainNotes: { type: Type.STRING },
            mainProblems: {
              type: Type.ARRAY,
              items: {
                type: Type.OBJECT,
                properties: {
                  name: { type: Type.STRING },
                  severity: { type: Type.STRING },
                  evidence: { type: Type.STRING },
                  explanation: { type: Type.STRING },
                },
                required: ['name', 'severity', 'evidence', 'explanation'],
              },
            },
            possibleCauses: {
              type: Type.ARRAY,
              items: { type: Type.STRING },
            },
            suggestions: {
              type: Type.ARRAY,
              items: { type: Type.STRING },
            },
            recommendations: {
              type: Type.ARRAY,
              items: { type: Type.STRING },
            },
            uncertainties: {
              type: Type.ARRAY,
              items: { type: Type.STRING },
            },
          },
          required: ['summary', 'mainProblems', 'possibleCauses', 'suggestions', 'uncertainties'],
        },
      },
    });

    const parsed = JSON.parse((response.text ?? '{}').trim());
    return res.json({
      available: true,
      model: 'gemini-4-hydrogen',
      analysis: parsed,
    });
  } catch (err) {
    console.warn('AI critic endpoint error, falling back to local explanation:', err?.message || err);
    return res.json({ available: false, reason: 'ai_unavailable' });
  }
});

app.get('/', (_req, res) => {
  res.sendFile(path.join(__dirname, 'index.html'));
});

const server = app.listen(port, () => {
  console.log(`Roadrunner Motion Studio listening on http://localhost:${port}`);
});

server.on('error', (err) => {
  console.error('Server failed to start:', err);
  process.exit(1);
});

const shutdown = () => {
  server.close(() => process.exit(0));
  setTimeout(() => process.exit(0), 500).unref();
};

process.on('SIGTERM', shutdown);
process.on('SIGINT', shutdown);
