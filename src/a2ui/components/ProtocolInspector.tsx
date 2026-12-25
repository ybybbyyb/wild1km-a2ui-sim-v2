import { useMemo, useState } from 'react';
import { createComponentImplementation } from '@a2ui/react';
import { CommonSchemas } from '@a2ui/web_core/v1_0';
import { z } from 'zod';
import { ChevronDown, ChevronUp, Terminal, Copy, Check } from 'lucide-react';

export const ProtocolInspectorApi = {
  name: 'ProtocolInspector',
  schema: z.object({
    messageCount: CommonSchemas.DynamicNumber,
    lastEventName: CommonSchemas.DynamicString,
    messagesJson: CommonSchemas.DynamicString,
    weight: z.number().optional(),
  }),
};

interface ProtocolLogEntry {
  id: number;
  ts: string;
  direction: 'AGENT -> RENDERER' | 'RENDERER -> AGENT';
  kind: string;
  payload: unknown;
}

export const ProtocolInspector = createComponentImplementation(
  ProtocolInspectorApi,
  ({ props }) => {
    const [open, setOpen] = useState(false);
    const [copied, setCopied] = useState(false);

    const entries: ProtocolLogEntry[] = useMemo(() => {
      try {
        return JSON.parse(props.messagesJson || '[]');
      } catch {
        return [];
      }
    }, [props.messagesJson]);

    const handleCopy = () => {
      navigator.clipboard?.writeText(JSON.stringify(entries.slice(0, 6), null, 2));
      setCopied(true);
      setTimeout(() => setCopied(false), 1500);
    };

    return (
      <div className={`protocol-drawer ${open ? 'open' : ''}`}>
        <div className="protocol-bar" onClick={() => setOpen((v) => !v)}>
          <div className="protocol-bar-left">
            <Terminal size={14} />
            <strong>Google A2UI v1.0 协议流监视器</strong>
            <span className="proto-pill">protocol: "1.0"</span>
            <span className="proto-pill muted">消息总数: {props.messageCount ?? 0}</span>
            <span className="proto-pill cyan">最近事件: {props.lastEventName || 'init'}</span>
          </div>
          <div className="protocol-bar-right">
            {open && (
              <button
                type="button"
                className="proto-copy-btn"
                onClick={(e) => {
                  e.stopPropagation();
                  handleCopy();
                }}
              >
                {copied ? <Check size={12} /> : <Copy size={12} />}
                {copied ? '已复制' : '复制 JSON'}
              </button>
            )}
            <span className="proto-toggle-label">
              {open ? '收起协议流' : '展开 A2UI 1.0 协议流'}
              {open ? <ChevronDown size={14} /> : <ChevronUp size={14} />}
            </span>
          </div>
        </div>

        {open && (
          <div className="protocol-body">
            {entries.map((entry) => (
              <div key={entry.id} className="proto-entry">
                <div className="proto-entry-head">
                  <span className={`dir ${entry.direction.startsWith('AGENT') ? 'in' : 'out'}`}>
                    {entry.direction}
                  </span>
                  <span className="kind">{entry.kind}</span>
                  <span className="ts">{entry.ts}</span>
                </div>
                <pre className="proto-json">{JSON.stringify(entry.payload, null, 2)}</pre>
              </div>
            ))}
          </div>
        )}
      </div>
    );
  }
);
