// FILIPE IHANCIS TEIXEIRA 

// nó function para reorganizacao dos segmentos tcp fragmentados (QOS1)
// OBS: colocar mqtt-in preferenciamento em deteccao de string
// nos testes praticos a autodeteccao se mostrou instavel para a fragmentacao (nao funciona 100% das vzs)

const TTL_MS = 60000;   // alterar somente se necessario (avaliar dps)

let parsed = null;
if (msg.payload && typeof msg.payload === "object" && !Buffer.isBuffer(msg.payload)) {
    parsed = msg.payload;
} else {
    let raw = Buffer.isBuffer(msg.payload) ? msg.payload.toString("utf8").trim() : String(msg.payload).trim();
    try {
        if (raw.startsWith("{") && raw.includes('"m":') && raw.includes('"n":')) {
            parsed = JSON.parse(raw);
        }
    } catch (e) {
        parsed = null;
    }
}

// se não for fragmento, segue direto para o Decrypt (espencrypt)
if (!parsed || parsed.m === undefined || !parsed.i || !parsed.n || parsed.d === undefined) {
    return msg;
}

// buffer em memória (indexado)
let store = context.get("reassemblyStore") || {};
const now = Date.now();

// limpeza de quadros ja expirados
for (const k of Object.keys(store)) {
    if (now - store[k].ts > TTL_MS) delete store[k];
}

const key = `${msg.topic}::${parsed.m}`;
if (!store[key]) {
    store[key] = {
        total: Number(parsed.n),
        parts: {},
        ts: now
    };
}

// armazena por índice (deduplica reenvios do qos 1)
store[key].parts[Number(parsed.i)] = parsed.d;
store[key].ts = now;

// verifica se todas as partes chegaram corretamente
const entry = store[key];
const receivedCount = Object.keys(entry.parts).length;

if (receivedCount === entry.total)
{
    let fullPayload = "";

    for (let idx = 1; idx <= entry.total; idx++) {
        if (entry.parts[idx] === undefined) {
            // Segurança extra caso algum índice falte
            context.set("reassemblyStore", store);
            return null;
        }
        fullPayload += entry.parts[idx];
    }

    delete store[key];
    context.set("reassemblyStore", store);

    msg.payload = fullPayload; // Payload reconstruído

    msg.reassembled = { msgId: parsed.m, parts: entry.total };
    return msg;
}

// Ainda aguardando as demais partes
context.set("reassemblyStore", store);
return null; 